// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "filters/filter_chain.hpp"
#include "rclcpp/rclcpp.hpp"
#include "safety_filters/safety_filters.hpp"

using safety_interfaces::Decision;
using safety_interfaces::EventCode;
using safety_interfaces::RobotModel;
using safety_interfaces::SafetyFrame;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

RobotModel make_model()
{
  RobotModel m;
  for (int i = 0; i < 2; ++i) {
    safety_interfaces::JointModel j;
    j.name = "joint" + std::to_string(i + 1);
    j.limits.has_position_limits = true;
    j.limits.min_position = -1.0;
    j.limits.max_position = 1.0;
    j.limits.has_velocity_limits = true;
    j.limits.max_velocity = 0.5;
    j.limits.has_effort_limits = true;
    j.limits.max_effort = 10.0;
    m.joints.push_back(j);
  }
  return m;
}

class FilterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    model_ = make_model();
    safety_interfaces::allocate_frame(frame_, model_, {"position"});
    frame_.time = 10.0;
    frame_.control_period = 0.01;
    frame_.nominal_period = 0.01;
    frame_.state.has_position = true;
    frame_.state.position = {0.0, 0.0};
    auto & c = frame_.commands[0];
    c.previous = {0.0, 0.0};
    c.value = c.reference = {0.0, 0.0};
  }

  std::shared_ptr<rclcpp::Node> make_node(const std::vector<rclcpp::Parameter> & params)
  {
    rclcpp::NodeOptions o;
    o.parameter_overrides(params);
    return std::make_shared<rclcpp::Node>("filter_test_" + std::to_string(counter_++), o);
  }

  template<class F>
  std::unique_ptr<F> make_filter(
    const std::vector<rclcpp::Parameter> & params, bool expect_ok = true)
  {
    node_ = make_node(params);
    auto f = std::make_unique<F>();
    auto & base = static_cast<filters::FilterBase<SafetyFrame> &>(*f);
    const bool ok = base.configure(
      "f.params", "f", node_->get_node_logging_interface(),
      node_->get_node_parameters_interface()) && f->configure_model(model_, {"position"});
    EXPECT_EQ(ok, expect_ok);
    return f;
  }

  RobotModel model_;
  SafetyFrame frame_;
  std::shared_ptr<rclcpp::Node> node_;
  int counter_ = 0;
};
}  // namespace

TEST_F(FilterTest, FiniteRejectsNaNCommand)
{
  auto f = make_filter<safety_filters::FiniteValueFilter>({});
  frame_.commands[0].value[1] = kNaN;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::REJECT);
  EXPECT_TRUE(frame_.status.has(EventCode::NON_FINITE_COMMAND));
}

TEST_F(FilterTest, FiniteRejectsInfAndSafeStopsOnBadState)
{
  auto f = make_filter<safety_filters::FiniteValueFilter>({});
  frame_.commands[0].value[0] = std::numeric_limits<double>::infinity();
  frame_.state.position[1] = kNaN;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::SAFE_STOP);
  EXPECT_TRUE(frame_.status.has(EventCode::NON_FINITE_STATE));
}

TEST_F(FilterTest, FiniteAllowsValid)
{
  auto f = make_filter<safety_filters::FiniteValueFilter>({});
  frame_.commands[0].value = {0.3, -0.2};
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::ALLOW);
}

TEST_F(FilterTest, InvalidActionStringFailsConfigure)
{
  make_filter<safety_filters::FiniteValueFilter>(
    {rclcpp::Parameter("f.params.on_command_violation", "ignore")}, false);
}

TEST_F(FilterTest, RangeClampsToModelLimits)
{
  auto f = make_filter<safety_filters::RangeLimitFilter>({});
  frame_.commands[0].value = {1.5, -0.5};
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::MODIFY);
  EXPECT_DOUBLE_EQ(frame_.commands[0].value[0], 1.0);
  EXPECT_DOUBLE_EQ(frame_.commands[0].value[1], -0.5);
  EXPECT_DOUBLE_EQ(frame_.commands[0].reference[0], 0.0) << "reference must not be modified";
}

TEST_F(FilterTest, RangeParamsOnlyTighten)
{
  auto f = make_filter<safety_filters::RangeLimitFilter>(
    {rclcpp::Parameter("f.params.max", std::vector<double>{2.0, 0.5}),
      rclcpp::Parameter("f.params.on_violation", "reject")});
  frame_.commands[0].value = {1.2, 0.6};
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::REJECT);
  ASSERT_EQ(frame_.status.num_events, 2u);  // joint1 > model 1.0 (param 2.0 ignored), joint2 > 0.5
}

TEST_F(FilterTest, RangeWrongArraySizeFails)
{
  make_filter<safety_filters::RangeLimitFilter>(
    {rclcpp::Parameter("f.params.max", std::vector<double>{0.5})}, false);
}

TEST_F(FilterTest, RangeRequiresLimits)
{
  model_.joints[1].limits.has_position_limits = false;
  make_filter<safety_filters::RangeLimitFilter>({}, false);
}

TEST_F(FilterTest, RateLimitClampsStep)
{
  auto f = make_filter<safety_filters::RateLimitFilter>(
    {rclcpp::Parameter("f.params.interface", "position"),
      rclcpp::Parameter("f.params.max_rate", 2.0)});
  frame_.commands[0].value = {0.5, 0.01};  // step 0.5 > 2.0*0.01
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::MODIFY);
  EXPECT_NEAR(frame_.commands[0].value[0], 0.02, 1e-12);
  EXPECT_NEAR(frame_.commands[0].value[1], 0.01, 1e-12);
}

TEST_F(FilterTest, RateLimitRequiresMaxRate)
{
  make_filter<safety_filters::RateLimitFilter>(
    {rclcpp::Parameter("f.params.interface", "position")}, false);
}

TEST_F(FilterTest, VelocityLimitUsesModelAndTightenParam)
{
  auto f = make_filter<safety_filters::VelocityLimitFilter>(
    {rclcpp::Parameter("f.params.max_velocity", std::vector<double>{0.1, 5.0})});
  frame_.commands[0].value = {0.1, 0.1};  // implied 10 rad/s on both
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::MODIFY);
  EXPECT_NEAR(frame_.commands[0].value[0], 0.001, 1e-12);  // 0.1 rad/s param
  EXPECT_NEAR(frame_.commands[0].value[1], 0.005, 1e-12);  // model 0.5 rad/s (5.0 ignored)
}

TEST_F(FilterTest, WatchdogUsesIngressTime)
{
  auto f = make_filter<safety_filters::WatchdogFilter>(
    {rclcpp::Parameter("f.params.timeout_ms", 100.0)});
  // No command yet and not required -> allowed.
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::ALLOW);
  frame_.ingress.has_command = true;
  frame_.ingress.receipt_time = 9.95;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::ALLOW);
  frame_.ingress.receipt_time = 9.85;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::SAFE_STOP);
  EXPECT_TRUE(frame_.status.has(EventCode::WATCHDOG_TIMEOUT));
}

TEST_F(FilterTest, WatchdogRequiresTimeout)
{
  make_filter<safety_filters::WatchdogFilter>({}, false);
}

TEST_F(FilterTest, FreshnessRejectsStaleAndFuture)
{
  auto f = make_filter<safety_filters::FreshnessFilter>(
    {rclcpp::Parameter("f.params.max_age_ms", 200.0)});
  frame_.ingress.has_command = true;
  frame_.ingress.receipt_time = 10.0;
  frame_.ingress.stamp_time = 9.9;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::ALLOW);
  frame_.ingress.stamp_time = 9.0;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::REJECT);
  EXPECT_TRUE(frame_.status.has(EventCode::STALE_COMMAND));
  frame_.status.clear();
  frame_.ingress.stamp_time = 11.0;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_TRUE(frame_.status.has(EventCode::FUTURE_COMMAND));
}

TEST_F(FilterTest, FreshnessRequireStamp)
{
  auto f = make_filter<safety_filters::FreshnessFilter>(
    {rclcpp::Parameter("f.params.max_age_ms", 200.0),
      rclcpp::Parameter("f.params.require_stamp", true)});
  frame_.ingress.has_command = true;
  frame_.ingress.receipt_time = 10.0;
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_TRUE(frame_.status.has(EventCode::MISSING_STAMP));
}

TEST_F(FilterTest, TrackingErrorDebounced)
{
  auto f = make_filter<safety_filters::TrackingErrorFilter>(
    {rclcpp::Parameter("f.params.max_position_error", 0.1),
      rclcpp::Parameter("f.params.violation_cycles", 2)});
  frame_.commands[0].previous = {0.5, 0.0};
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::ALLOW);
  ASSERT_TRUE(f->update(frame_, frame_));
  EXPECT_EQ(frame_.status.decision, Decision::SAFE_STOP);
  EXPECT_TRUE(frame_.status.has(EventCode::TRACKING_ERROR));
}

TEST_F(FilterTest, TwoBufferUpdateDoesNotTouchInput)
{
  auto f = make_filter<safety_filters::RangeLimitFilter>({});
  frame_.commands[0].value = {1.5, 0.0};
  SafetyFrame out;
  ASSERT_TRUE(f->update(frame_, out));
  EXPECT_DOUBLE_EQ(frame_.commands[0].value[0], 1.5);
  EXPECT_DOUBLE_EQ(out.commands[0].value[0], 1.0);
}

TEST(EventBuffer, OverflowCountsDropped)
{
  safety_interfaces::SafetyStatus s;
  for (size_t i = 0; i < safety_interfaces::SafetyStatus::kMaxEvents + 3; ++i) {
    s.report(Decision::MODIFY, EventCode::RATE_LIMIT);
  }
  EXPECT_EQ(s.num_events, safety_interfaces::SafetyStatus::kMaxEvents);
  EXPECT_EQ(s.dropped_events, 3u);
  s.report(Decision::SAFE_STOP, EventCode::WATCHDOG_TIMEOUT);
  EXPECT_EQ(s.decision, Decision::SAFE_STOP);
}

// The plugins must be loadable by the *standard* ros/filters FilterChain.
TEST_F(FilterTest, StandardFilterChainLoadsPlugins)
{
  auto node = make_node(
  {
    rclcpp::Parameter("chain.filter1.name", "finite"),
    rclcpp::Parameter("chain.filter1.type", "safety_filters/FiniteValueFilter"),
    rclcpp::Parameter("chain.filter2.name", "range"),
    rclcpp::Parameter("chain.filter2.type", "safety_filters/RangeLimitFilter"),
  });
  filters::FilterChain<SafetyFrame> chain(safety_interfaces::kFrameTypeName);
  ASSERT_TRUE(
    chain.configure(
      "chain", node->get_node_logging_interface(), node->get_node_parameters_interface()));
  frame_.commands[0].value = {3.0, 0.0};
  SafetyFrame out;
  ASSERT_TRUE(chain.update(frame_, out));
  EXPECT_DOUBLE_EQ(out.commands[0].value[0], 1.0);
  EXPECT_EQ(out.status.decision, Decision::MODIFY);
}
