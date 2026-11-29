// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Robot specific safe stop strategies (pluginlib base class
// "safety_controllers::SafeStopStrategy"). The SafetyController asks the strategy for
// the commands to send while in SAFE_STOP. Robots with special needs (gravity
// compensation in effort mode, braking profiles, ...) provide their own plugin.

#ifndef SAFETY_CONTROLLERS__SAFE_STOP_STRATEGY_HPP_
#define SAFETY_CONTROLLERS__SAFE_STOP_STRATEGY_HPP_

#include <string>
#include <vector>

#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "safety_interfaces/safety_frame.hpp"

namespace safety_controllers
{

class SafeStopStrategy
{
public:
  virtual ~SafeStopStrategy() = default;

  /// Non-RT. `param_prefix` ends with '.', e.g. "safe_stop.".
  virtual bool configure(
    const std::string & param_prefix,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
    const safety_interfaces::RobotModel & model,
    const std::vector<std::string> & command_interfaces) = 0;

  /// RT. Called once in the cycle in which SAFE_STOP is entered.
  virtual void enter(const safety_interfaces::SafetyFrame & frame) = 0;

  /// RT. Write the safe stop command into `frame.commands[*].value`.
  /// Return false if no valid stop command can be produced (e.g. state unavailable);
  /// the controller then keeps the previous hardware command.
  virtual bool compute(safety_interfaces::SafetyFrame & frame) = 0;
};

/// Holds the position measured when the stop is entered; velocity commands are set to 0;
/// effort commands keep the last value sent ("hold", default) or are set to 0 ("zero").
/// Params: <prefix>effort_mode ("hold" | "zero").
class HoldPositionStop : public SafeStopStrategy
{
public:
  bool configure(
    const std::string & param_prefix,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
    const safety_interfaces::RobotModel & model,
    const std::vector<std::string> & command_interfaces) override;
  void enter(const safety_interfaces::SafetyFrame & frame) override;
  bool compute(safety_interfaces::SafetyFrame & frame) override;

private:
  std::vector<double> hold_;
  std::vector<double> effort_hold_;
  bool zero_effort_ = false;
};

/// Commands zero velocity (velocity controlled bases / arms). Position commands hold the
/// position measured at stop entry if a position interface exists.
class ZeroVelocityStop : public HoldPositionStop
{
public:
  bool compute(safety_interfaces::SafetyFrame & frame) override;
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__SAFE_STOP_STRATEGY_HPP_
