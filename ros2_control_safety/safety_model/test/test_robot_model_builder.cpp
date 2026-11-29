// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "safety_model/robot_model_builder.hpp"

namespace
{
std::string read_file(const std::string & path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}
}  // namespace

class ModelTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(ModelTest, LimitsFromUrdfAndRos2ControlTag)
{
  safety_interfaces::RobotModel model;
  std::string error;
  ASSERT_TRUE(
    safety_model::build_robot_model(
      read_file(TEST_URDF), {"joint1", "joint2"}, {}, nullptr, nullptr, model, error)) << error;
  ASSERT_EQ(model.size(), 2u);
  EXPECT_EQ(model.joints[0].name, "joint1");
  EXPECT_TRUE(model.joints[0].limits.has_position_limits);
  EXPECT_DOUBLE_EQ(model.joints[0].limits.min_position, -1.57);
  EXPECT_DOUBLE_EQ(model.joints[0].limits.max_velocity, 1.0);
  EXPECT_DOUBLE_EQ(model.joints[0].limits.max_effort, 10.0);
  // <ros2_control> command_interface min/max is tighter than the URDF limit.
  EXPECT_DOUBLE_EQ(model.joints[1].limits.min_position, -0.9);
  EXPECT_DOUBLE_EQ(model.joints[1].limits.max_position, 0.9);
}

TEST_F(ModelTest, ParametersCanOnlyTighten)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(
  {
    rclcpp::Parameter("joint_limits.joint1.has_velocity_limits", true),
    rclcpp::Parameter("joint_limits.joint1.max_velocity", 0.25),  // tighter -> used
    rclcpp::Parameter("joint_limits.joint2.has_velocity_limits", true),
    rclcpp::Parameter("joint_limits.joint2.max_velocity", 5.0),  // looser -> ignored
  });
  auto node = std::make_shared<rclcpp::Node>("model_test", opts);
  safety_interfaces::RobotModel model;
  std::string error;
  ASSERT_TRUE(
    safety_model::build_robot_model(
      read_file(TEST_URDF), {"joint1", "joint2"}, {}, node->get_node_parameters_interface(),
      node->get_node_logging_interface(), model, error)) << error;
  EXPECT_DOUBLE_EQ(model.joints[0].limits.max_velocity, 0.25);
  EXPECT_DOUBLE_EQ(model.joints[1].limits.max_velocity, 0.5);
}

TEST_F(ModelTest, MissingJointFails)
{
  safety_interfaces::RobotModel model;
  std::string error;
  EXPECT_FALSE(
    safety_model::build_robot_model(
      read_file(TEST_URDF), {"joint1", "nope"}, {}, nullptr, nullptr, model, error));
  EXPECT_NE(error.find("nope"), std::string::npos);
}

TEST_F(ModelTest, InvalidUrdfFails)
{
  safety_interfaces::RobotModel model;
  std::string error;
  EXPECT_FALSE(
    safety_model::build_robot_model("<robot", {"joint1"}, {}, nullptr, nullptr, model, error));
  EXPECT_FALSE(
    safety_model::build_robot_model("", {"joint1"}, {}, nullptr, nullptr, model, error));
}

TEST(TightenLimits, KeepsMostRestrictive)
{
  joint_limits::JointLimits a, b;
  a.has_position_limits = true;
  a.min_position = -1.0;
  a.max_position = 1.0;
  b.has_position_limits = true;
  b.min_position = -2.0;   // looser
  b.max_position = 0.5;    // tighter
  b.has_effort_limits = true;
  b.max_effort = 3.0;      // new
  EXPECT_EQ(safety_model::tighten_limits(a, b), 1u);
  EXPECT_DOUBLE_EQ(a.min_position, -1.0);
  EXPECT_DOUBLE_EQ(a.max_position, 0.5);
  EXPECT_TRUE(a.has_effort_limits);
  EXPECT_DOUBLE_EQ(a.max_effort, 3.0);
}
