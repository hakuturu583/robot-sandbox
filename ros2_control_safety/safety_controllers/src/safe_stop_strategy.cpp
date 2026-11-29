// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_controllers/safe_stop_strategy.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace safety_controllers
{

using safety_interfaces::InterfaceType;

bool HoldPositionStop::configure(
  const std::string & param_prefix,
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
  const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
  const safety_interfaces::RobotModel & model,
  const std::vector<std::string> & /*command_interfaces*/)
{
  const std::string name = param_prefix + "effort_mode";
  if (!params->has_parameter(name)) {
    params->declare_parameter(name, rclcpp::ParameterValue(std::string("hold")));
  }
  const auto mode = params->get_parameter(name).as_string();
  if (mode != "hold" && mode != "zero") {
    RCLCPP_ERROR(logging->get_logger(), "%s must be 'hold' or 'zero'", name.c_str());
    return false;
  }
  zero_effort_ = mode == "zero";
  hold_.assign(model.size(), std::numeric_limits<double>::quiet_NaN());
  effort_hold_.assign(model.size(), 0.0);
  return true;
}

void HoldPositionStop::enter(const safety_interfaces::SafetyFrame & frame)
{
  const auto * pos = frame.find(InterfaceType::POSITION);
  for (size_t j = 0; j < hold_.size(); ++j) {
    double h = std::numeric_limits<double>::quiet_NaN();
    if (frame.state.has_position && std::isfinite(frame.state.position[j])) {
      h = frame.state.position[j];
    } else if (pos && std::isfinite(pos->previous[j])) {
      h = pos->previous[j];
    }
    // Never hold outside the position limits.
    const auto & l = frame.model->joints[j].limits;
    if (std::isfinite(h) && l.has_position_limits) {
      h = std::min(std::max(h, l.min_position), l.max_position);
    }
    hold_[j] = h;
  }
  if (const auto * eff = frame.find(InterfaceType::EFFORT)) {
    for (size_t j = 0; j < effort_hold_.size(); ++j) {
      effort_hold_[j] = std::isfinite(eff->previous[j]) ? eff->previous[j] : 0.0;
    }
  }
}

bool HoldPositionStop::compute(safety_interfaces::SafetyFrame & frame)
{
  bool ok = true;
  for (auto & ch : frame.commands) {
    for (size_t j = 0; j < ch.value.size(); ++j) {
      switch (ch.type) {
        case InterfaceType::POSITION:
          ch.value[j] = hold_[j];
          ok = ok && std::isfinite(hold_[j]);
          break;
        case InterfaceType::VELOCITY:
        case InterfaceType::ACCELERATION:
          ch.value[j] = 0.0;
          break;
        case InterfaceType::EFFORT:
          ch.value[j] = zero_effort_ ? 0.0 : effort_hold_[j];
          break;
        default:
          ch.value[j] = ch.previous[j];
          break;
      }
    }
  }
  return ok;
}

bool ZeroVelocityStop::compute(safety_interfaces::SafetyFrame & frame)
{
  // Same as HoldPositionStop; kept as a distinct plugin so that configurations state the
  // intent explicitly for velocity controlled robots.
  return HoldPositionStop::compute(frame);
}

}  // namespace safety_controllers

PLUGINLIB_EXPORT_CLASS(safety_controllers::HoldPositionStop, safety_controllers::SafeStopStrategy)
PLUGINLIB_EXPORT_CLASS(safety_controllers::ZeroVelocityStop, safety_controllers::SafeStopStrategy)
