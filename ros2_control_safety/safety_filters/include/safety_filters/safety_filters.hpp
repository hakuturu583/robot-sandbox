// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Hardware independent safety filters. Each one is a standard
// filters::FilterBase<safety_interfaces::SafetyFrame> exported with pluginlib.
//
// All filters support in-place operation (`update(frame, frame)`), which the
// SafetyController uses to avoid copying frames, and the classic two-buffer
// operation of filters::FilterChain.

#ifndef SAFETY_FILTERS__SAFETY_FILTERS_HPP_
#define SAFETY_FILTERS__SAFETY_FILTERS_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "safety_interfaces/safety_filter.hpp"

namespace safety_filters
{

using safety_interfaces::Decision;
using safety_interfaces::EventCode;
using safety_interfaces::InterfaceType;
using safety_interfaces::RobotModel;
using safety_interfaces::SafetyFrame;

/// What a filter does when it detects a violation.
enum class ViolationAction : uint8_t {CLAMP, REJECT, SAFE_STOP};

/// Parse "clamp" | "reject" | "safe_stop". Returns false for unknown strings or when
/// `allow_clamp` is false and "clamp" is given.
bool parse_action(const std::string & s, bool allow_clamp, ViolationAction & out);

inline Decision to_decision(ViolationAction a)
{
  switch (a) {
    case ViolationAction::CLAMP: return Decision::MODIFY;
    case ViolationAction::REJECT: return Decision::REJECT;
    case ViolationAction::SAFE_STOP: return Decision::SAFE_STOP;
  }
  return Decision::SAFE_STOP;
}

/// Copy input to output unless the chain runs in place.
inline void pass_through(const SafetyFrame & in, SafetyFrame & out)
{
  if (&in != &out) {out = in;}
}

/// Rejects NaN / Inf commands and requests a safe stop on NaN / Inf state.
/// Params: check_state (bool, true), on_command_violation ("reject"),
///         on_state_violation ("safe_stop").
class FiniteValueFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  bool check_state_ = true;
  ViolationAction command_action_ = ViolationAction::REJECT;
  ViolationAction state_action_ = ViolationAction::SAFE_STOP;
};

/// Keeps command values inside [min, max]. Limits come from the robot model
/// (URDF / ros2_control / joint_limits) and can be tightened by parameters.
/// Params: interfaces (string[], default: all), on_violation ("clamp"),
///         margin (double, 0.0), min / max (scalar or per joint, optional),
///         require_limits (bool, true).
class RangeLimitFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool configure_model(
    const RobotModel & model, const std::vector<std::string> & command_interfaces) override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  struct ChannelLimits
  {
    std::string interface_name;
    std::vector<double> min, max;
    std::vector<uint8_t> active;
  };
  std::vector<std::string> interfaces_;
  ViolationAction action_ = ViolationAction::CLAMP;
  double margin_ = 0.0;
  bool require_limits_ = true;
  std::vector<ChannelLimits> limits_;
  std::vector<int> channel_index_;  // index into frame.commands for limits_[k]
};

/// Limits the change of a command between two cycles to max_rate * dt.
/// Params: interface (string, required), max_rate (scalar or per joint, required, units/s),
///         on_violation ("clamp").
class RateLimitFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool configure_model(
    const RobotModel & model, const std::vector<std::string> & command_interfaces) override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  std::string interface_;
  ViolationAction action_ = ViolationAction::CLAMP;
  std::vector<double> max_rate_;
  int channel_ = -1;
};

/// Velocity limit: clamps velocity commands and the implied velocity of position commands.
/// Limits come from the model and can be tightened with `max_velocity`.
/// Params: max_velocity (scalar or per joint, optional), on_violation ("clamp").
class VelocityLimitFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool configure_model(
    const RobotModel & model, const std::vector<std::string> & command_interfaces) override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  ViolationAction action_ = ViolationAction::CLAMP;
  std::vector<double> max_velocity_;
  int position_channel_ = -1;
  int velocity_channel_ = -1;
};

/// Detects missing external commands using the trusted ingress receipt time
/// (not the control loop rate).
/// Params: timeout_ms (double, required > 0), require_initial_command (bool, false),
///         on_timeout ("safe_stop").
class WatchdogFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  double timeout_ = 0.0;
  bool require_initial_command_ = false;
  ViolationAction action_ = ViolationAction::SAFE_STOP;
};

/// Rejects commands whose header stamp is too old (or in the future) at receipt time.
/// Params: max_age_ms (double, required > 0), max_future_ms (double, 50),
///         require_stamp (bool, false), on_violation ("reject").
class FreshnessFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;

private:
  double max_age_ = 0.0;
  double max_future_ = 0.05;
  bool require_stamp_ = false;
  ViolationAction action_ = ViolationAction::REJECT;
};

/// Detects a large difference between the command sent last cycle and the measured state.
/// Params: max_position_error (scalar or per joint, required),
///         violation_cycles (int, 3): consecutive cycles before triggering,
///         on_violation ("safe_stop").
class TrackingErrorFilter : public safety_interfaces::SafetyFilter
{
public:
  bool configure() override;
  bool configure_model(
    const RobotModel & model, const std::vector<std::string> & command_interfaces) override;
  bool update(const SafetyFrame & in, SafetyFrame & out) override;
  void reset() override;

private:
  std::vector<double> max_error_;
  std::vector<int> counters_;
  int violation_cycles_ = 3;
  ViolationAction action_ = ViolationAction::SAFE_STOP;
  int position_channel_ = -1;
};

}  // namespace safety_filters

#endif  // SAFETY_FILTERS__SAFETY_FILTERS_HPP_
