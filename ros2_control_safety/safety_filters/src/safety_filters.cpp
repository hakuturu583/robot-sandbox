// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_filters/safety_filters.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace safety_filters
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

int find_channel(const std::vector<std::string> & names, InterfaceType t)
{
  for (size_t i = 0; i < names.size(); ++i) {
    if (safety_interfaces::interface_type_from_name(names[i]) == t) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int find_channel(const std::vector<std::string> & names, const std::string & name)
{
  for (size_t i = 0; i < names.size(); ++i) {
    if (names[i] == name) {return static_cast<int>(i);}
  }
  return -1;
}

std::vector<std::string> channel_names(const SafetyFrame & f)
{
  std::vector<std::string> n;
  for (const auto & c : f.commands) {n.push_back(c.interface_name);}
  return n;
}

/// Pick the tighter of a model limit and a parameter override (NaN = not given).
double tighter_max(double model_value, bool model_has, double param_value)
{
  const bool p = std::isfinite(param_value);
  if (model_has && std::isfinite(model_value)) {
    return p ? std::min(model_value, param_value) : model_value;
  }
  return p ? param_value : kNaN;
}
}  // namespace

bool parse_action(const std::string & s, bool allow_clamp, ViolationAction & out)
{
  if (s == "clamp" && allow_clamp) {out = ViolationAction::CLAMP; return true;}
  if (s == "reject") {out = ViolationAction::REJECT; return true;}
  if (s == "safe_stop") {out = ViolationAction::SAFE_STOP; return true;}
  return false;
}

#define SAFETY_FILTER_PARSE_ACTION(param, default_str, allow_clamp, member) \
  do { \
    std::string s__; \
    getParam(param, s__, true, default_str); \
    if (!parse_action(s__, allow_clamp, member)) { \
      RCLCPP_ERROR( \
        logger(), "Filter '%s': invalid value '%s' for '%s'", filter_name_.c_str(), s__.c_str(), \
        param); \
      return false; \
    } \
  } while (0)

// Lazily run configure_model when used from a plain filters::FilterChain (not RT safe there;
// the SafetyController always calls configure_model in its configure step).
#define SAFETY_FILTER_ENSURE_MODEL(ready_flag, frame) \
  do { \
    if (!(ready_flag)) { \
      if ((frame).model == nullptr || \
        !configure_model(*(frame).model, channel_names(frame))) {return false;} \
    } \
  } while (0)

// ---------------------------------------------------------------- FiniteValueFilter
bool FiniteValueFilter::configure()
{
  getParam("check_state", check_state_, true, true);
  SAFETY_FILTER_PARSE_ACTION("on_command_violation", "reject", false, command_action_);
  SAFETY_FILTER_PARSE_ACTION("on_state_violation", "safe_stop", false, state_action_);
  return true;
}

bool FiniteValueFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  for (auto & ch : out.commands) {
    for (size_t j = 0; j < ch.value.size(); ++j) {
      if (!std::isfinite(ch.value[j])) {
        out.report(to_decision(command_action_), EventCode::NON_FINITE_COMMAND,
          static_cast<int32_t>(j), ch.value[j]);
      }
    }
  }
  if (check_state_) {
    auto check = [&](bool has, const std::vector<double> & v) {
        if (!has) {return;}
        for (size_t j = 0; j < v.size(); ++j) {
          if (!std::isfinite(v[j])) {
            out.report(to_decision(state_action_), EventCode::NON_FINITE_STATE,
              static_cast<int32_t>(j), v[j]);
          }
        }
      };
    check(out.state.has_position, out.state.position);
    check(out.state.has_velocity, out.state.velocity);
    check(out.state.has_effort, out.state.effort);
  }
  return true;
}

// ---------------------------------------------------------------- RangeLimitFilter
bool RangeLimitFilter::configure()
{
  getParam("interfaces", interfaces_, true, std::vector<std::string>{});
  SAFETY_FILTER_PARSE_ACTION("on_violation", "clamp", true, action_);
  getParam("margin", margin_, true, 0.0);
  getParam("require_limits", require_limits_, true, true);
  if (!(margin_ >= 0.0)) {
    RCLCPP_ERROR(logger(), "Filter '%s': margin must be >= 0", filter_name_.c_str());
    return false;
  }
  limits_.clear();
  return true;
}

bool RangeLimitFilter::configure_model(
  const RobotModel & model, const std::vector<std::string> & command_interfaces)
{
  const size_t n = model.size();
  std::vector<double> pmin, pmax;
  if (!get_per_joint_param("min", n, pmin) || !get_per_joint_param("max", n, pmax)) {
    return false;
  }
  const auto names = interfaces_.empty() ? command_interfaces : interfaces_;
  limits_.clear();
  channel_index_.clear();
  for (const auto & name : names) {
    const int idx = find_channel(command_interfaces, name);
    if (idx < 0) {
      RCLCPP_ERROR(
        logger(), "Filter '%s': interface '%s' is not a command interface of the controller",
        filter_name_.c_str(), name.c_str());
      return false;
    }
    ChannelLimits cl;
    cl.interface_name = name;
    cl.min.assign(n, kNaN);
    cl.max.assign(n, kNaN);
    cl.active.assign(n, 0);
    const auto type = safety_interfaces::interface_type_from_name(name);
    for (size_t j = 0; j < n; ++j) {
      const auto & jm = model.joints[j];
      const auto & l = jm.limits;
      double lo = kNaN, hi = kNaN;
      switch (type) {
        case InterfaceType::POSITION:
          if (l.has_position_limits) {lo = l.min_position; hi = l.max_position;}
          break;
        case InterfaceType::VELOCITY:
          if (l.has_velocity_limits) {lo = -l.max_velocity; hi = l.max_velocity;}
          break;
        case InterfaceType::ACCELERATION:
          if (l.has_acceleration_limits) {lo = -l.max_acceleration; hi = l.max_acceleration;}
          break;
        case InterfaceType::EFFORT:
          if (l.has_effort_limits) {lo = -l.max_effort; hi = l.max_effort;}
          break;
        default:
          break;
      }
      // Parameter overrides may only tighten.
      if (std::isfinite(pmin[j])) {lo = std::isfinite(lo) ? std::max(lo, pmin[j]) : pmin[j];}
      if (std::isfinite(pmax[j])) {hi = std::isfinite(hi) ? std::min(hi, pmax[j]) : pmax[j];}
      if (std::isfinite(lo) && std::isfinite(hi)) {
        lo += margin_;
        hi -= margin_;
        if (lo > hi) {
          RCLCPP_ERROR(
            logger(), "Filter '%s': empty range for joint '%s' (%s)", filter_name_.c_str(),
            jm.name.c_str(), name.c_str());
          return false;
        }
        cl.min[j] = lo;
        cl.max[j] = hi;
        cl.active[j] = 1;
      } else {
        const bool exempt = type == InterfaceType::POSITION && jm.continuous;
        if (require_limits_ && !exempt) {
          RCLCPP_ERROR(
            logger(), "Filter '%s': joint '%s' has no '%s' limits (set require_limits: false "
            "to allow)", filter_name_.c_str(), jm.name.c_str(), name.c_str());
          return false;
        }
      }
    }
    limits_.push_back(cl);
    channel_index_.push_back(idx);
  }
  return true;
}

bool RangeLimitFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  SAFETY_FILTER_ENSURE_MODEL(!channel_index_.empty() || !limits_.empty(), out);
  for (size_t k = 0; k < limits_.size(); ++k) {
    auto & ch = out.commands[static_cast<size_t>(channel_index_[k])];
    const auto & cl = limits_[k];
    const auto code = ch.type == InterfaceType::POSITION ? EventCode::POSITION_LIMIT :
      ch.type == InterfaceType::VELOCITY ? EventCode::VELOCITY_LIMIT :
      ch.type == InterfaceType::ACCELERATION ? EventCode::ACCELERATION_LIMIT :
      EventCode::EFFORT_LIMIT;
    for (size_t j = 0; j < ch.value.size(); ++j) {
      const double v = ch.value[j];
      if (!cl.active[j] || !std::isfinite(v)) {continue;}
      if (v < cl.min[j] || v > cl.max[j]) {
        out.report(to_decision(action_), code, static_cast<int32_t>(j), v);
        if (action_ == ViolationAction::CLAMP) {
          ch.value[j] = std::clamp(v, cl.min[j], cl.max[j]);
        }
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------- RateLimitFilter
bool RateLimitFilter::configure()
{
  getParam("interface", interface_, true, std::string{});
  if (interface_.empty()) {
    RCLCPP_ERROR(logger(), "Filter '%s': 'interface' is required", filter_name_.c_str());
    return false;
  }
  SAFETY_FILTER_PARSE_ACTION("on_violation", "clamp", true, action_);
  max_rate_.clear();
  channel_ = -1;
  return true;
}

bool RateLimitFilter::configure_model(
  const RobotModel & model, const std::vector<std::string> & command_interfaces)
{
  channel_ = find_channel(command_interfaces, interface_);
  if (channel_ < 0) {
    RCLCPP_ERROR(
      logger(), "Filter '%s': interface '%s' is not a command interface of the controller",
      filter_name_.c_str(), interface_.c_str());
    return false;
  }
  if (!get_per_joint_param("max_rate", model.size(), max_rate_)) {return false;}
  for (size_t j = 0; j < max_rate_.size(); ++j) {
    if (!(max_rate_[j] > 0.0)) {
      RCLCPP_ERROR(
        logger(), "Filter '%s': 'max_rate' is required and must be > 0 (joint '%s')",
        filter_name_.c_str(), model.joints[j].name.c_str());
      return false;
    }
  }
  return true;
}

bool RateLimitFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  SAFETY_FILTER_ENSURE_MODEL(channel_ >= 0, out);
  auto & ch = out.commands[static_cast<size_t>(channel_)];
  const double dt = out.dt();
  if (!(dt > 0.0)) {return false;}
  for (size_t j = 0; j < ch.value.size(); ++j) {
    const double v = ch.value[j];
    const double p = ch.previous[j];
    if (!std::isfinite(v) || !std::isfinite(p)) {continue;}
    const double max_step = max_rate_[j] * dt;
    const double step = v - p;
    if (std::abs(step) > max_step) {
      out.report(to_decision(action_), EventCode::RATE_LIMIT, static_cast<int32_t>(j), step / dt);
      if (action_ == ViolationAction::CLAMP) {
        ch.value[j] = p + std::copysign(max_step, step);
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------- VelocityLimitFilter
bool VelocityLimitFilter::configure()
{
  SAFETY_FILTER_PARSE_ACTION("on_violation", "clamp", true, action_);
  max_velocity_.clear();
  position_channel_ = velocity_channel_ = -1;
  return true;
}

bool VelocityLimitFilter::configure_model(
  const RobotModel & model, const std::vector<std::string> & command_interfaces)
{
  std::vector<double> param;
  if (!get_per_joint_param("max_velocity", model.size(), param)) {return false;}
  max_velocity_.assign(model.size(), kNaN);
  for (size_t j = 0; j < model.size(); ++j) {
    const auto & l = model.joints[j].limits;
    max_velocity_[j] = tighter_max(l.max_velocity, l.has_velocity_limits, param[j]);
    if (!(max_velocity_[j] > 0.0)) {
      RCLCPP_ERROR(
        logger(), "Filter '%s': no velocity limit for joint '%s' (URDF or max_velocity)",
        filter_name_.c_str(), model.joints[j].name.c_str());
      return false;
    }
  }
  position_channel_ = find_channel(command_interfaces, InterfaceType::POSITION);
  velocity_channel_ = find_channel(command_interfaces, InterfaceType::VELOCITY);
  if (position_channel_ < 0 && velocity_channel_ < 0) {
    RCLCPP_ERROR(
      logger(), "Filter '%s': needs a position or velocity command interface",
      filter_name_.c_str());
    return false;
  }
  return true;
}

bool VelocityLimitFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  SAFETY_FILTER_ENSURE_MODEL(!max_velocity_.empty(), out);
  const auto d = to_decision(action_);
  if (velocity_channel_ >= 0) {
    auto & ch = out.commands[static_cast<size_t>(velocity_channel_)];
    for (size_t j = 0; j < ch.value.size(); ++j) {
      const double v = ch.value[j];
      if (std::isfinite(v) && std::abs(v) > max_velocity_[j]) {
        out.report(d, EventCode::VELOCITY_LIMIT, static_cast<int32_t>(j), v);
        if (action_ == ViolationAction::CLAMP) {
          ch.value[j] = std::copysign(max_velocity_[j], v);
        }
      }
    }
  }
  if (position_channel_ >= 0) {
    auto & ch = out.commands[static_cast<size_t>(position_channel_)];
    const double dt = out.dt();
    if (!(dt > 0.0)) {return false;}
    for (size_t j = 0; j < ch.value.size(); ++j) {
      const double v = ch.value[j];
      const double p = ch.previous[j];
      if (!std::isfinite(v) || !std::isfinite(p)) {continue;}
      const double max_step = max_velocity_[j] * dt;
      const double step = v - p;
      if (std::abs(step) > max_step) {
        out.report(d, EventCode::VELOCITY_LIMIT, static_cast<int32_t>(j), step / dt);
        if (action_ == ViolationAction::CLAMP) {
          ch.value[j] = p + std::copysign(max_step, step);
        }
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------- WatchdogFilter
bool WatchdogFilter::configure()
{
  double timeout_ms = 0.0;
  getParam("timeout_ms", timeout_ms, true, 0.0);
  if (!(timeout_ms > 0.0)) {
    RCLCPP_ERROR(logger(), "Filter '%s': 'timeout_ms' must be > 0", filter_name_.c_str());
    return false;
  }
  timeout_ = timeout_ms * 1e-3;
  getParam("require_initial_command", require_initial_command_, true, false);
  SAFETY_FILTER_PARSE_ACTION("on_timeout", "safe_stop", false, action_);
  return true;
}

bool WatchdogFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  if (!out.ingress.has_command) {
    if (require_initial_command_) {
      out.report(to_decision(action_), EventCode::WATCHDOG_TIMEOUT, -1, 0.0);
    }
    return true;
  }
  const double age = out.time - out.ingress.receipt_time;
  if (age > timeout_) {
    out.report(to_decision(action_), EventCode::WATCHDOG_TIMEOUT, -1, age);
  }
  return true;
}

// ---------------------------------------------------------------- FreshnessFilter
bool FreshnessFilter::configure()
{
  double max_age_ms = 0.0, max_future_ms = 50.0;
  getParam("max_age_ms", max_age_ms, true, 0.0);
  getParam("max_future_ms", max_future_ms, true, 50.0);
  if (!(max_age_ms > 0.0) || !(max_future_ms >= 0.0)) {
    RCLCPP_ERROR(
      logger(), "Filter '%s': 'max_age_ms' must be > 0 and 'max_future_ms' >= 0",
      filter_name_.c_str());
    return false;
  }
  max_age_ = max_age_ms * 1e-3;
  max_future_ = max_future_ms * 1e-3;
  getParam("require_stamp", require_stamp_, true, false);
  SAFETY_FILTER_PARSE_ACTION("on_violation", "reject", false, action_);
  return true;
}

bool FreshnessFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  if (!out.ingress.has_command) {return true;}
  if (out.ingress.stamp_time <= 0.0) {
    if (require_stamp_) {
      out.report(to_decision(action_), EventCode::MISSING_STAMP);
    }
    return true;
  }
  const double latency = out.ingress.receipt_time - out.ingress.stamp_time;
  if (latency > max_age_) {
    out.report(to_decision(action_), EventCode::STALE_COMMAND, -1, latency);
  } else if (latency < -max_future_) {
    out.report(to_decision(action_), EventCode::FUTURE_COMMAND, -1, latency);
  }
  return true;
}

// ---------------------------------------------------------------- TrackingErrorFilter
bool TrackingErrorFilter::configure()
{
  getParam("violation_cycles", violation_cycles_, true, 3);
  if (violation_cycles_ < 1) {
    RCLCPP_ERROR(logger(), "Filter '%s': violation_cycles must be >= 1", filter_name_.c_str());
    return false;
  }
  SAFETY_FILTER_PARSE_ACTION("on_violation", "safe_stop", false, action_);
  max_error_.clear();
  position_channel_ = -1;
  return true;
}

bool TrackingErrorFilter::configure_model(
  const RobotModel & model, const std::vector<std::string> & command_interfaces)
{
  position_channel_ = find_channel(command_interfaces, InterfaceType::POSITION);
  if (position_channel_ < 0) {
    RCLCPP_ERROR(
      logger(), "Filter '%s': needs a position command interface", filter_name_.c_str());
    return false;
  }
  if (!get_per_joint_param("max_position_error", model.size(), max_error_)) {return false;}
  for (size_t j = 0; j < max_error_.size(); ++j) {
    if (!(max_error_[j] > 0.0)) {
      RCLCPP_ERROR(
        logger(), "Filter '%s': 'max_position_error' is required and must be > 0",
        filter_name_.c_str());
      return false;
    }
  }
  counters_.assign(model.size(), 0);
  return true;
}

void TrackingErrorFilter::reset()
{
  std::fill(counters_.begin(), counters_.end(), 0);
}

bool TrackingErrorFilter::update(const SafetyFrame & in, SafetyFrame & out)
{
  pass_through(in, out);
  SAFETY_FILTER_ENSURE_MODEL(position_channel_ >= 0, out);
  if (!out.state.has_position) {return false;}
  const auto & ch = out.commands[static_cast<size_t>(position_channel_)];
  for (size_t j = 0; j < ch.previous.size() && j < out.state.position.size(); ++j) {
    const double p = ch.previous[j];
    const double s = out.state.position[j];
    if (!std::isfinite(p) || !std::isfinite(s)) {continue;}
    const double err = std::abs(p - s);
    if (err > max_error_[j]) {
      if (++counters_[j] >= violation_cycles_) {
        out.report(to_decision(action_), EventCode::TRACKING_ERROR, static_cast<int32_t>(j), err);
      }
    } else {
      counters_[j] = 0;
    }
  }
  return true;
}

}  // namespace safety_filters

PLUGINLIB_EXPORT_CLASS(
  safety_filters::FiniteValueFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::RangeLimitFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::RateLimitFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::VelocityLimitFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::WatchdogFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::FreshnessFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
PLUGINLIB_EXPORT_CLASS(
  safety_filters::TrackingErrorFilter, filters::FilterBase<safety_interfaces::SafetyFrame>)
