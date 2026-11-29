// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_model/robot_model_builder.hpp"

#include <cmath>
#include <exception>
#include <string>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "joint_limits/joint_limits_rosparam.hpp"
#include "joint_limits/joint_limits_urdf.hpp"
#include "rclcpp/logging.hpp"
#include "urdf/model.h"

namespace safety_model
{

namespace
{

// Tighten an upper bound (max_*): smaller is safer.
bool tighten_max(bool & has, double & value, bool cand_has, double cand)
{
  if (!cand_has || !std::isfinite(cand)) {return false;}
  if (!has || !std::isfinite(value)) {
    has = true;
    value = cand;
    return false;
  }
  if (cand <= value) {
    value = cand;
    return false;
  }
  return true;  // candidate would loosen
}

}  // namespace

size_t tighten_limits(
  joint_limits::JointLimits & l, const joint_limits::JointLimits & c)
{
  size_t loosened = 0;
  if (c.has_position_limits && std::isfinite(c.min_position) && std::isfinite(c.max_position)) {
    if (!l.has_position_limits) {
      l.has_position_limits = true;
      l.min_position = c.min_position;
      l.max_position = c.max_position;
    } else {
      if (c.min_position >= l.min_position) {l.min_position = c.min_position;} else {++loosened;}
      if (c.max_position <= l.max_position) {l.max_position = c.max_position;} else {++loosened;}
    }
  }
  loosened += tighten_max(l.has_velocity_limits, l.max_velocity, c.has_velocity_limits,
      c.max_velocity);
  loosened += tighten_max(l.has_acceleration_limits, l.max_acceleration,
      c.has_acceleration_limits, c.max_acceleration);
  loosened += tighten_max(l.has_deceleration_limits, l.max_deceleration,
      c.has_deceleration_limits, c.max_deceleration);
  loosened += tighten_max(l.has_jerk_limits, l.max_jerk, c.has_jerk_limits, c.max_jerk);
  loosened += tighten_max(l.has_effort_limits, l.max_effort, c.has_effort_limits, c.max_effort);
  return loosened;
}

bool build_robot_model(
  const std::string & robot_description, const std::vector<std::string> & joints,
  const BuildOptions & options,
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
  const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
  safety_interfaces::RobotModel & model, std::string & error)
{
  const auto logger = logging ? logging->get_logger() : rclcpp::get_logger("safety_model");
  model = safety_interfaces::RobotModel{};
  model.robot_description = robot_description;

  if (joints.empty()) {
    error = "no joints configured";
    return false;
  }
  if (robot_description.empty()) {
    error = "robot_description is empty";
    return false;
  }

  urdf::Model urdf_model;
  if (!urdf_model.initString(robot_description)) {
    error = "failed to parse robot_description as URDF";
    return false;
  }

  std::vector<hardware_interface::HardwareInfo> hw_infos;
  if (options.use_ros2_control_tag_limits) {
    try {
      hw_infos = hardware_interface::parse_control_resources_from_urdf(robot_description);
    } catch (const std::exception & e) {
      // A description without <ros2_control> tags is valid for the model.
      RCLCPP_WARN(logger, "Could not parse <ros2_control> tags: %s", e.what());
    }
  }

  for (const auto & name : joints) {
    safety_interfaces::JointModel jm;
    jm.name = name;
    const auto urdf_joint = urdf_model.getJoint(name);
    if (!urdf_joint) {
      error = "joint '" + name + "' not found in robot_description";
      return false;
    }
    jm.continuous = urdf_joint->type == urdf::Joint::CONTINUOUS;
    joint_limits::JointLimits from_urdf;
    if (joint_limits::getJointLimits(urdf_joint, from_urdf)) {
      tighten_limits(jm.limits, from_urdf);
    }

    for (const auto & hw : hw_infos) {
      const auto it = hw.limits.find(name);
      if (it != hw.limits.end()) {
        if (const size_t n = tighten_limits(jm.limits, it->second)) {
          RCLCPP_WARN(
            logger, "Joint '%s': %zu <ros2_control> limit(s) looser than URDF were ignored",
            name.c_str(), n);
        }
      }
    }

    if (options.use_parameter_limits && params && logging) {
      joint_limits::JointLimits from_params;
      // Declares the standard `joint_limits.<joint>.*` parameters (values from overrides).
      joint_limits::declare_parameters(name, params, logging);
      // joint_limits overwrites fields that are present as parameters.
      if (joint_limits::get_joint_limits(name, params, logging, from_params)) {
        if (const size_t n = tighten_limits(jm.limits, from_params)) {
          RCLCPP_WARN(
            logger, "Joint '%s': %zu joint_limits parameter(s) looser than the URDF were ignored",
            name.c_str(), n);
        }
      }
    }

    if (jm.limits.has_position_limits && jm.limits.min_position > jm.limits.max_position) {
      error = "joint '" + name + "' has min_position > max_position";
      return false;
    }
    model.joints.push_back(jm);
  }
  return true;
}

}  // namespace safety_model
