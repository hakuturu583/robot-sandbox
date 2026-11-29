// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Base class for safety filters.
//
// A safety filter IS a standard `filters::FilterBase<safety_interfaces::SafetyFrame>`
// (ros/filters). It is exported with pluginlib for the base class
//   "filters::FilterBase<safety_interfaces::SafetyFrame>"
// and can therefore also be loaded by a plain `filters::FilterChain<SafetyFrame>`.
//
// The only addition is an optional, non-real-time hook `configure_model()` which the
// SafetyController calls once after `configure()` so that filters can validate their
// parameters against the robot model (joint count, limits) and pre-compute per-joint
// buffers. A filter rejecting the model makes controller configuration fail
// ("invalid filter configuration -> refuse to start").

#ifndef SAFETY_INTERFACES__SAFETY_FILTER_HPP_
#define SAFETY_INTERFACES__SAFETY_FILTER_HPP_

#include <cmath>
#include <string>
#include <vector>

#include "filters/filter_base.hpp"
#include "safety_interfaces/safety_frame.hpp"

namespace safety_interfaces
{

/// Pluginlib base class name used by the safety filter chain.
constexpr const char kFilterBaseClassName[] = "filters::FilterBase<safety_interfaces::SafetyFrame>";
/// Data type string to pass to `filters::FilterChain<SafetyFrame>(...)`.
constexpr const char kFrameTypeName[] = "safety_interfaces::SafetyFrame";

class SafetyFilter : public filters::FilterBase<SafetyFrame>
{
public:
  ~SafetyFilter() override = default;

  /// Non-RT. Validate parameters against the model and allocate buffers.
  /// Return false (and log) when the configuration is invalid.
  virtual bool configure_model(
    const RobotModel & /*model*/, const std::vector<std::string> & /*command_interfaces*/)
  {
    return true;
  }

  /// Non-RT. Called when the SafetyController is (re)activated.
  virtual void reset() {}

protected:
  rclcpp::Logger logger() const
  {
    return logging_interface_ ? logging_interface_->get_logger() :
           rclcpp::get_logger("safety_filter");
  }

  /// Read a per-joint double parameter. The parameter may be given as a scalar `<name>`
  /// (applied to all joints) or as an array `<name>` with one value per joint.
  /// If not given, `out` is filled with NaN (meaning "use the model default").
  /// Returns false if the array has the wrong size.
  bool get_per_joint_param(
    const std::string & name, size_t num_joints, std::vector<double> & out)
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    out.assign(num_joints, nan);
    const std::string full = param_prefix_ + name;
    if (!params_interface_->has_parameter(full)) {
      // Not declared yet: only declare if an override exists, with its own type.
      const auto & overrides = params_interface_->get_parameter_overrides();
      auto it = overrides.find(full);
      if (it == overrides.end()) {
        return true;
      }
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.name = name;
      desc.dynamic_typing = true;
      desc.read_only = true;
      params_interface_->declare_parameter(full, it->second, desc);
    }
    const auto p = params_interface_->get_parameter(full);
    switch (p.get_type()) {
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        out.assign(num_joints, p.as_double());
        return true;
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        out.assign(num_joints, static_cast<double>(p.as_int()));
        return true;
      case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: {
          const auto v = p.as_double_array();
          if (v.size() != num_joints) {
            RCLCPP_ERROR(
              logger(), "Filter '%s': parameter '%s' has %zu values, expected %zu (one per joint)",
              filter_name_.c_str(), full.c_str(), v.size(), num_joints);
            return false;
          }
          out = v;
          return true;
        }
      default:
        RCLCPP_ERROR(
          logger(), "Filter '%s': parameter '%s' must be a double or a double array",
          filter_name_.c_str(), full.c_str());
        return false;
    }
  }
};

}  // namespace safety_interfaces

#endif  // SAFETY_INTERFACES__SAFETY_FILTER_HPP_
