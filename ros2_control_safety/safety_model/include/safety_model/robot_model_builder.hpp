// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Builds a safety_interfaces::RobotModel from existing ROS 2 sources, in this order:
//   1. URDF <joint><limit .../></joint> (joint_limits::getJointLimits)
//   2. ros2_control tag <command_interface name="position"><param name="min/max">
//   3. ROS 2 parameters `joint_limits.<joint>.*` (joint_limits rosparam convention)
// Later sources may only TIGHTEN limits; a looser value is ignored with a warning.
// No custom URDF tags are used.

#ifndef SAFETY_MODEL__ROBOT_MODEL_BUILDER_HPP_
#define SAFETY_MODEL__ROBOT_MODEL_BUILDER_HPP_

#include <string>
#include <vector>

#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "safety_interfaces/safety_frame.hpp"

namespace safety_model
{

struct BuildOptions
{
  /// Read `joint_limits.<joint>.*` parameters from the node (if interfaces are given).
  bool use_parameter_limits = true;
  /// Read <ros2_control> command interface min/max params from the robot description.
  bool use_ros2_control_tag_limits = true;
};

/// Merge `candidate` into `limits`, keeping the most restrictive value of each field.
/// Returns the number of fields that were ignored because they would loosen a limit.
size_t tighten_limits(
  joint_limits::JointLimits & limits, const joint_limits::JointLimits & candidate);

/// Build the model for `joints` (in the given order).
/// Returns false and fills `error` when the URDF cannot be parsed or a joint is missing.
bool build_robot_model(
  const std::string & robot_description, const std::vector<std::string> & joints,
  const BuildOptions & options,
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
  const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
  safety_interfaces::RobotModel & model, std::string & error);

}  // namespace safety_model

#endif  // SAFETY_MODEL__ROBOT_MODEL_BUILDER_HPP_
