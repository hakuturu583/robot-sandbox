// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_controllers/safety_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "safety_model/robot_model_builder.hpp"

namespace safety_controllers
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using safety_interfaces::Decision;
using safety_interfaces::EventCode;
using safety_interfaces::InterfaceType;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Fixed diagnostic value slots.
enum DiagKey : size_t
{
  K_DECISION = 0, K_LATCHED, K_LAST_EVENT, K_LAST_EVENT_JOINT, K_CYCLES, K_MODIFY, K_REJECT,
  K_SAFE_STOP, K_OVERRUNS, K_WRITE_FAIL, K_UPD_P50, K_UPD_P95, K_UPD_P99, K_UPD_MAX, K_UPD_MEAN,
  K_PER_P99, K_PER_MAX, K_INGRESS_SEQ, K_CMD_AGE, K_ING_LAT_MAX, K_ING_LATE, K_ING_COUNT,
  K_NUM_FIXED
};
const char * const kDiagNames[K_NUM_FIXED] = {
  "decision", "safe_stop_latched", "last_event", "last_event_joint", "cycles", "modify_count",
  "reject_count", "safe_stop_count", "cycle_overruns", "command_write_failures",
  "update_p50_us", "update_p95_us", "update_p99_us", "update_max_us", "update_mean_us",
  "period_p99_us", "period_max_us", "ingress_sequence", "command_age_ms",
  "ingress_latency_max_ms", "ingress_late_100ms", "ingress_count"};

void set_value(std::string & dst, const char * fmt, double v)
{
  char buf[48];
  std::snprintf(buf, sizeof(buf), fmt, v);
  dst.assign(buf);
}
}  // namespace

SafetyController::SafetyController()
: stop_loader_(std::make_unique<pluginlib::ClassLoader<SafeStopStrategy>>(
      "safety_controllers", "safety_controllers::SafeStopStrategy"))
{
}

SafetyController::~SafetyController()
{
  stop_strategy_.reset();
  chain_.clear();
}

CallbackReturn SafetyController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<std::string>>("command_interfaces", {"position"});
    auto_declare<std::vector<std::string>>("state_interfaces", {"position", "velocity"});
    auto_declare<std::vector<std::string>>(
      "mandatory_filters", {"safety_filters/FiniteValueFilter"});
    auto_declare<std::string>("safe_stop.type", "safety_controllers/HoldPositionStop");
    auto_declare<int>("max_consecutive_rejects", 10);
    auto_declare<bool>("latch_safe_stop", true);
    auto_declare<double>("reject_hold_tolerance", 0.0);
    auto_declare<double>("diagnostics_rate", 10.0);
    auto_declare<double>("status_rate", 10.0);
    auto_declare<double>("overrun_tolerance", 0.5);
    auto_declare<bool>("safe_stop_on_overrun", false);
    auto_declare<bool>("verify_model_limits", true);
    auto_declare<std::vector<std::string>>("ingress.topics", {});
    auto_declare<std::vector<std::string>>("ingress.types", {});
    auto_declare<std::vector<bool>>("ingress.stamped", {});
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool SafetyController::read_params(std::string & error)
{
  auto n = get_node();
  Params p;
  p.joints = n->get_parameter("joints").as_string_array();
  p.command_interfaces = n->get_parameter("command_interfaces").as_string_array();
  p.state_interfaces = n->get_parameter("state_interfaces").as_string_array();
  p.mandatory_filters = n->get_parameter("mandatory_filters").as_string_array();
  p.safe_stop_type = n->get_parameter("safe_stop.type").as_string();
  p.max_consecutive_rejects = static_cast<int>(n->get_parameter("max_consecutive_rejects").as_int());
  p.latch_safe_stop = n->get_parameter("latch_safe_stop").as_bool();
  p.reject_hold_tolerance = n->get_parameter("reject_hold_tolerance").as_double();
  p.diagnostics_rate = n->get_parameter("diagnostics_rate").as_double();
  p.status_rate = n->get_parameter("status_rate").as_double();
  p.overrun_tolerance = n->get_parameter("overrun_tolerance").as_double();
  p.safe_stop_on_overrun = n->get_parameter("safe_stop_on_overrun").as_bool();
  p.verify_model_limits = n->get_parameter("verify_model_limits").as_bool();
  const auto topics = n->get_parameter("ingress.topics").as_string_array();
  const auto types = n->get_parameter("ingress.types").as_string_array();
  const auto stamped = n->get_parameter("ingress.stamped").as_bool_array();

  if (p.joints.empty()) {error = "'joints' must not be empty"; return false;}
  if (std::set<std::string>(p.joints.begin(), p.joints.end()).size() != p.joints.size()) {
    error = "'joints' contains duplicates";
    return false;
  }
  if (p.command_interfaces.empty()) {error = "'command_interfaces' must not be empty"; return false;}
  std::set<InterfaceType> types_seen;
  for (const auto & ci : p.command_interfaces) {
    const auto t = safety_interfaces::interface_type_from_name(ci);
    if (t == InterfaceType::OTHER) {
      error = "unsupported command interface '" + ci + "'";
      return false;
    }
    if (!types_seen.insert(t).second) {error = "duplicate command interface '" + ci + "'"; return false;}
  }
  const bool has_pos_cmd = types_seen.count(InterfaceType::POSITION) > 0;
  const bool has_pos_state = std::find(p.state_interfaces.begin(), p.state_interfaces.end(),
      "position") != p.state_interfaces.end();
  if (has_pos_cmd && !has_pos_state) {
    error = "a 'position' state interface is required for position commands";
    return false;
  }
  if (p.max_consecutive_rejects < 0) {error = "max_consecutive_rejects must be >= 0"; return false;}
  if (!(p.diagnostics_rate >= 0.0)) {error = "diagnostics_rate must be >= 0"; return false;}
  if (!(p.status_rate >= 0.0)) {error = "status_rate must be >= 0"; return false;}
  if (!(p.overrun_tolerance > 0.0)) {error = "overrun_tolerance must be > 0"; return false;}
  if (topics.size() != types.size() || (!stamped.empty() && stamped.size() != topics.size())) {
    error = "ingress.topics, ingress.types (and ingress.stamped if given) must have equal size";
    return false;
  }
  for (size_t i = 0; i < topics.size(); ++i) {
    p.ingress.push_back({topics[i], types[i], stamped.empty() ? true : stamped[i]});
  }
  params_ = p;
  return true;
}

InterfaceConfiguration SafetyController::command_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : params_.joints) {
    for (const auto & i : params_.command_interfaces) {c.names.push_back(j + "/" + i);}
  }
  return c;
}

InterfaceConfiguration SafetyController::state_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : params_.joints) {
    for (const auto & i : params_.state_interfaces) {c.names.push_back(j + "/" + i);}
  }
  return c;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SafetyController::on_export_reference_interfaces_list()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> refs;
  const std::string prefix = get_node()->get_name();
  for (const auto & j : params_.joints) {
    for (const auto & i : params_.command_interfaces) {
      refs.push_back(std::make_shared<hardware_interface::CommandInterface>(prefix + "/" + j, i));
    }
  }
  return refs;
}

bool SafetyController::on_set_chained_mode(bool /*chained_mode*/) {return true;}

controller_interface::return_type SafetyController::update_reference_from_subscribers(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // Not chained: there is no reference topic on purpose. The references keep the hold
  // values written at activation, i.e. the robot holds its position.
  return controller_interface::return_type::OK;
}

CallbackReturn SafetyController::on_configure(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();
  std::string error;
  if (!read_params(error)) {
    RCLCPP_ERROR(logger, "Invalid parameters: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }

  safety_model::BuildOptions opts;
  if (!safety_model::build_robot_model(
      get_robot_description(), params_.joints, opts, get_node()->get_node_parameters_interface(),
      get_node()->get_node_logging_interface(), model_, error))
  {
    RCLCPP_ERROR(logger, "Failed to build robot model: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }

  safety_interfaces::allocate_frame(frame_, model_, params_.command_interfaces);
  const auto rate = get_update_rate();
  frame_.nominal_period = rate > 0 ? 1.0 / static_cast<double>(rate) : 0.01;
  diag_every_ = params_.diagnostics_rate > 0.0 ?
    std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(
      (1.0 / frame_.nominal_period) / params_.diagnostics_rate))) : 0;
  status_every_ = params_.status_rate > 0.0 ?
    std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(
      (1.0 / frame_.nominal_period) / params_.status_rate))) : 0;
  report_channel_ = 0;
  for (size_t k = 0; k < params_.command_interfaces.size(); ++k) {
    if (params_.command_interfaces[k] == "position") {report_channel_ = static_cast<int>(k);}
  }

  if (!chain_.configure(
      "filter_chain", get_node()->get_node_parameters_interface(),
      get_node()->get_node_logging_interface(), model_, params_.command_interfaces, error))
  {
    RCLCPP_ERROR(logger, "Safety filter chain configuration failed: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }
  for (const auto & m : params_.mandatory_filters) {
    bool found = false;
    for (size_t i = 0; i < chain_.size(); ++i) {found = found || chain_.type(i) == m;}
    if (!found) {
      RCLCPP_ERROR(logger, "Mandatory safety filter '%s' is not in the filter chain", m.c_str());
      return CallbackReturn::FAILURE;
    }
  }

  try {
    stop_strategy_ = stop_loader_->createSharedInstance(params_.safe_stop_type);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Failed to load safe stop strategy '%s': %s",
      params_.safe_stop_type.c_str(), e.what());
    return CallbackReturn::FAILURE;
  }
  if (!stop_strategy_->configure(
      "safe_stop.", get_node()->get_node_parameters_interface(),
      get_node()->get_node_logging_interface(), model_, params_.command_interfaces))
  {
    RCLCPP_ERROR(logger, "Safe stop strategy configuration failed");
    return CallbackReturn::FAILURE;
  }

  // State interface index lookup.
  const size_t S = params_.state_interfaces.size();
  state_pos_idx_.assign(params_.joints.size(), -1);
  state_vel_idx_.assign(params_.joints.size(), -1);
  state_eff_idx_.assign(params_.joints.size(), -1);
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    for (size_t s = 0; s < S; ++s) {
      const int idx = static_cast<int>(j * S + s);
      const auto & n = params_.state_interfaces[s];
      if (n == "position") {state_pos_idx_[j] = idx;}
      if (n == "velocity") {state_vel_idx_[j] = idx;}
      if (n == "effort") {state_eff_idx_[j] = idx;}
    }
  }
  frame_.state.has_position = state_pos_idx_[0] >= 0;
  frame_.state.has_velocity = state_vel_idx_[0] >= 0;
  frame_.state.has_effort = state_eff_idx_[0] >= 0;

  if (!ingress_.start(get_node(), params_.ingress, error)) {
    RCLCPP_ERROR(logger, "Ingress monitor: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }

  reset_srv_ = get_node()->create_service<std_srvs::srv::Trigger>(
    "~/reset_safe_stop",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      reset_requested_.store(true);
      res->success = true;
      res->message = "safe stop reset requested; it is re-evaluated in the next control cycle";
    });

  diag_pub_raw_ = get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::SystemDefaultsQoS());
  status_pub_raw_ = get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "~/status", rclcpp::SystemDefaultsQoS());
  diag_pub_ = std::make_unique<DiagPub>(diag_pub_raw_);
  status_pub_ = std::make_unique<DiagPub>(status_pub_raw_);
  safety_status_raw_ = get_node()->create_publisher<safety_msgs::msg::SafetyStatus>(
    "~/safety_status", rclcpp::SystemDefaultsQoS());
  safety_status_pub_ = std::make_unique<StatusPub>(safety_status_raw_);
  init_diagnostics_message();
  init_status_message();

  RCLCPP_INFO(
    logger, "SafetyController configured: %zu joints, %zu command interfaces, %zu filters, "
    "%zu ingress topics, safe stop '%s'", params_.joints.size(), params_.command_interfaces.size(),
    chain_.size(), params_.ingress.size(), params_.safe_stop_type.c_str());
  return CallbackReturn::SUCCESS;
}

void SafetyController::init_diagnostics_message()
{
  diag_msg_.status.resize(1);
  auto & st = diag_msg_.status[0];
  st.name = std::string(get_node()->get_name()) + ": safety";
  st.hardware_id = "ros2_control_safety";
  st.values.clear();
  for (size_t i = 0; i < K_NUM_FIXED; ++i) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = kDiagNames[i];
    kv.value.reserve(48);
    st.values.push_back(kv);
  }
  for (size_t i = 0; i < chain_.size(); ++i) {
    for (const char * suffix : {".p99_us", ".max_us", ".mean_us"}) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = "filter." + chain_.name(i) + suffix;
      kv.value.reserve(48);
      st.values.push_back(kv);
    }
  }
  st.message.reserve(64);
}

void SafetyController::init_status_message()
{
  status_msg_.controller = get_node()->get_name();
  status_msg_.interface = params_.command_interfaces[static_cast<size_t>(report_channel_)];
  status_msg_.joint_names = params_.joints;
  status_msg_.requested.assign(params_.joints.size(), kNaN);
  status_msg_.applied.assign(params_.joints.size(), kNaN);
  status_msg_.events.reserve(StatusWindow::kMaxEvents);
  status_msg_.decision_name.reserve(16);
}

void SafetyController::publish_status(const rclcpp::Time & time)
{
  auto & m = status_msg_;
  const auto & w = status_window_;
  m.header.stamp = time;
  m.decision = static_cast<uint8_t>(w.decision);
  m.decision_name.assign(safety_interfaces::to_string(w.decision));
  m.safe_stop_latched = latched_;
  m.has_command = frame_.ingress.has_command;
  const int64_t stamp_ns = frame_.ingress.stamp_ns;  // exact, for correlation by the app
  m.command_stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  m.command_stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
  m.command_sequence = frame_.ingress.sequence;
  m.command_age = frame_.ingress.has_command ? frame_.time - frame_.ingress.receipt_time : -1.0;
  m.window_duration = frame_.time - w.start;
  m.cycles = w.cycles;
  m.modify_cycles = w.modify_cycles;
  m.reject_cycles = w.reject_cycles;
  m.safe_stop_cycles = w.safe_stop_cycles;
  m.events.resize(w.num_events);
  for (size_t i = 0; i < w.num_events; ++i) {
    const auto & e = w.events[i];
    auto & o = m.events[i];
    o.decision = static_cast<uint8_t>(e.decision);
    o.code = static_cast<uint16_t>(e.code);
    o.code_name.assign(safety_interfaces::to_string(e.code));
    if (e.joint >= 0 && static_cast<size_t>(e.joint) < params_.joints.size()) {
      o.joint.assign(params_.joints[static_cast<size_t>(e.joint)]);
      o.interface.assign(m.interface);
    } else {
      o.joint.clear();
      o.interface.clear();
    }
    o.requested = e.requested;
    o.applied = e.applied;
    o.count = e.count;
  }
  const auto & ch = frame_.commands[static_cast<size_t>(report_channel_)];
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    m.requested[j] = ch.reference[j];
    m.applied[j] = ch.previous[j];
  }
  if (safety_status_pub_) {std::ignore = safety_status_pub_->try_publish(m);}
  published_decision_ = w.decision;
  last_status_cycle_ = cycles_;
  status_window_.reset(frame_.time);
}

void SafetyController::read_state()
{
  auto rd = [this](int idx) {
      if (idx < 0) {return kNaN;}
      const auto v = state_interfaces_[static_cast<size_t>(idx)].get_optional();
      if (!v.has_value()) {
        frame_.report(Decision::SAFE_STOP, EventCode::STATE_READ_FAILURE);
        return kNaN;
      }
      return v.value();
    };
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    frame_.state.position[j] = rd(state_pos_idx_[j]);
    frame_.state.velocity[j] = rd(state_vel_idx_[j]);
    frame_.state.effort[j] = rd(state_eff_idx_[j]);
  }
}

CallbackReturn SafetyController::on_activate(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();
  frame_.status.clear();
  read_state();
  const bool has_pos_cmd = frame_.find(InterfaceType::POSITION) != nullptr;
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    if (has_pos_cmd && !std::isfinite(frame_.state.position[j])) {
      RCLCPP_ERROR(
        logger, "Refusing to activate: position state of joint '%s' is not available/finite",
        params_.joints[j].c_str());
      return CallbackReturn::FAILURE;
    }
  }
  // Initial command: hold the current state.
  for (auto & ch : frame_.commands) {
    for (size_t j = 0; j < ch.value.size(); ++j) {
      double v = 0.0;
      if (ch.type == InterfaceType::POSITION) {
        v = frame_.state.position[j];
      } else if (ch.type == InterfaceType::EFFORT && std::isfinite(frame_.state.effort[j])) {
        v = frame_.state.effort[j];
      }
      ch.previous[j] = ch.value[j] = ch.reference[j] = v;
    }
  }
  const size_t K = params_.command_interfaces.size();
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    for (size_t k = 0; k < K; ++k) {
      std::ignore = ordered_exported_reference_interfaces_[j * K + k]->set_value(
        frame_.commands[k].value[j]);
    }
  }
  // NOTE: a latched safe stop survives re-activation. The controller_manager re-activates
  // this controller whenever an upstream controller is (de)activated (chained mode switch),
  // so clearing the latch here would let a controller switch bypass it. Only the trusted
  // ~/reset_safe_stop service (or on_cleanup) clears it.
  in_safe_stop_ = false;
  consecutive_rejects_ = 0;
  last_decision_ = Decision::ALLOW;
  cycles_ = count_modify_ = count_reject_ = count_safe_stop_ = overruns_ = write_failures_ = 0;
  update_timing_.reset();
  period_timing_.reset();
  status_window_.reset(get_node()->now().seconds());
  diag_window_.reset(get_node()->now().seconds());
  published_decision_ = Decision::ALLOW;
  for (size_t i = 0; i < chain_.size(); ++i) {chain_.timing(i).reset();}
  chain_.reset();
  ingress_.clear_history();
  write_commands();
  if (latched_) {
    RCLCPP_WARN(logger, "SafetyController active with a LATCHED safe stop (reset required)");
  } else {
    RCLCPP_INFO(logger, "SafetyController active; holding current state until commanded");
  }
  return CallbackReturn::SUCCESS;
}

void SafetyController::enter_safe_stop(bool latch)
{
  if (!in_safe_stop_) {
    stop_strategy_->enter(frame_);
    in_safe_stop_ = true;
    ++count_safe_stop_;
  }
  if (latch && params_.latch_safe_stop) {latched_ = true;}
  const bool ok = stop_strategy_->compute(frame_);
  if (!ok || !verify(frame_, false)) {
    // Last resort: keep what the hardware already has.
    for (auto & ch : frame_.commands) {ch.value = ch.previous;}
  }
}

CallbackReturn SafetyController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Leave the hardware with a safe command (hold) when this controller stops.
  if (stop_strategy_ && !command_interfaces_.empty()) {
    frame_.status.clear();
    read_state();
    in_safe_stop_ = false;
    enter_safe_stop(false);  // hold, but a normal deactivation does not latch
    write_commands();
    RCLCPP_WARN(get_node()->get_logger(), "SafetyController deactivated: hold command written");
  }
  in_safe_stop_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafetyController::on_cleanup(const rclcpp_lifecycle::State &)
{
  latched_ = false;
  ingress_.stop();
  reset_srv_.reset();
  diag_pub_.reset();
  status_pub_.reset();
  safety_status_pub_.reset();
  safety_status_raw_.reset();
  diag_pub_raw_.reset();
  status_pub_raw_.reset();
  stop_strategy_.reset();
  chain_.clear();
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafetyController::on_error(const rclcpp_lifecycle::State & s)
{
  on_deactivate(s);
  return CallbackReturn::SUCCESS;
}

bool SafetyController::verify(safety_interfaces::SafetyFrame & f, bool check_rate)
{
  bool ok = true;
  const double dt = f.dt();
  for (const auto & ch : f.commands) {
    for (size_t j = 0; j < ch.value.size(); ++j) {
      const double v = ch.value[j];
      if (!std::isfinite(v)) {
        f.status.report(Decision::SAFE_STOP, EventCode::VERIFICATION_FAILED,
          static_cast<int32_t>(j), -1, v);
        ok = false;
        continue;
      }
      if (!params_.verify_model_limits) {continue;}
      const auto & l = model_.joints[j].limits;
      constexpr double eps = 1e-9;
      bool bad = false;
      switch (ch.type) {
        case InterfaceType::POSITION:
          bad = l.has_position_limits &&
            (v < l.min_position - eps || v > l.max_position + eps);
          if (!bad && check_rate && l.has_velocity_limits && std::isfinite(ch.previous[j]) &&
            dt > 0.0)
          {
            bad = std::abs(v - ch.previous[j]) > l.max_velocity * dt * (1.0 + 1e-6) + eps;
          }
          break;
        case InterfaceType::VELOCITY:
          bad = l.has_velocity_limits && std::abs(v) > l.max_velocity + eps;
          break;
        case InterfaceType::ACCELERATION:
          bad = l.has_acceleration_limits && std::abs(v) > l.max_acceleration + eps;
          break;
        case InterfaceType::EFFORT:
          bad = l.has_effort_limits && std::abs(v) > l.max_effort + eps;
          break;
        default:
          break;
      }
      if (bad) {
        f.status.report(Decision::SAFE_STOP, EventCode::VERIFICATION_FAILED,
          static_cast<int32_t>(j), -1, v);
        ok = false;
      }
    }
  }
  return ok;
}

bool SafetyController::fallback_is_valid(const safety_interfaces::SafetyFrame & f) const
{
  for (const auto & ch : f.commands) {
    for (size_t j = 0; j < ch.previous.size(); ++j) {
      const double v = ch.previous[j];
      if (!std::isfinite(v)) {return false;}
      const auto & l = model_.joints[j].limits;
      if (ch.type == InterfaceType::POSITION) {
        if (l.has_position_limits && (v < l.min_position || v > l.max_position)) {return false;}
        if (params_.reject_hold_tolerance > 0.0 && f.state.has_position &&
          std::isfinite(f.state.position[j]) &&
          std::abs(v - f.state.position[j]) > params_.reject_hold_tolerance)
        {
          return false;
        }
      } else if (ch.type == InterfaceType::VELOCITY) {
        if (l.has_velocity_limits && std::abs(v) > l.max_velocity) {return false;}
      } else if (ch.type == InterfaceType::EFFORT) {
        if (l.has_effort_limits && std::abs(v) > l.max_effort) {return false;}
      }
    }
  }
  return true;
}

void SafetyController::write_commands()
{
  const size_t K = frame_.commands.size();
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    for (size_t k = 0; k < K; ++k) {
      const double v = frame_.commands[k].value[j];
      if (!command_interfaces_[j * K + k].set_value(v)) {
        ++write_failures_;
        frame_.report(Decision::SAFE_STOP, EventCode::COMMAND_WRITE_FAILURE,
          static_cast<int32_t>(j));
      }
      frame_.commands[k].previous[j] = v;
    }
  }
}

controller_interface::return_type SafetyController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  ++cycles_;

  frame_.status.clear();
  frame_.time = time.seconds();
  frame_.control_period = period.seconds();
  frame_.cycle = cycles_;

  // Control period supervision (cycle 1 has no meaningful period).
  if (cycles_ > 1) {
    period_timing_.record(period.nanoseconds());
    if (frame_.control_period > frame_.nominal_period * (1.0 + params_.overrun_tolerance)) {
      ++overruns_;
      frame_.status.report(
        params_.safe_stop_on_overrun ? Decision::SAFE_STOP : Decision::ALLOW,
        EventCode::CYCLE_OVERRUN, -1, -1, frame_.control_period);
    }
  }

  read_state();

  const size_t K = frame_.commands.size();
  for (size_t j = 0; j < params_.joints.size(); ++j) {
    for (size_t k = 0; k < K; ++k) {
      const auto r = ordered_exported_reference_interfaces_[j * K + k]->get_optional();
      const double v = r.has_value() ? r.value() : kNaN;
      frame_.commands[k].reference[j] = v;
      frame_.commands[k].value[j] = v;
    }
  }
  ingress_.read(frame_.ingress);

  if (reset_requested_.exchange(false)) {
    latched_ = false;
    in_safe_stop_ = false;
    consecutive_rejects_ = 0;
    chain_.reset();
  }

  chain_.update(frame_);  // failures are reported into frame_.status as SAFE_STOP

  if (latched_) {
    frame_.status.report(Decision::SAFE_STOP, EventCode::LATCHED);
  }

  Decision d = frame_.status.decision;
  if (d <= Decision::MODIFY) {
    if (verify(frame_, true)) {
      consecutive_rejects_ = 0;
    }
  } else if (d == Decision::REJECT) {
    ++consecutive_rejects_;
    if (consecutive_rejects_ > params_.max_consecutive_rejects) {
      frame_.status.report(Decision::SAFE_STOP, EventCode::REJECT_ESCALATION, -1, -1,
        consecutive_rejects_);
    } else if (fallback_is_valid(frame_)) {
      // Conditional hold of the last command that passed the safety checks.
      for (auto & ch : frame_.commands) {ch.value = ch.previous;}
    } else {
      frame_.status.report(Decision::SAFE_STOP, EventCode::INVALID_FALLBACK);
    }
  }

  d = frame_.status.decision;
  if (d == Decision::SAFE_STOP) {
    enter_safe_stop(true);
  } else {
    in_safe_stop_ = false;
  }

  write_commands();

  d = frame_.status.decision;
  if (d == Decision::SAFE_STOP && !in_safe_stop_) {
    // Write failure detected while writing: enter safe stop for the next cycle.
    enter_safe_stop(true);
  }
  switch (d) {
    case Decision::MODIFY: ++count_modify_; break;
    case Decision::REJECT: ++count_reject_; break;
    default: break;
  }
  last_decision_ = d;
  status_window_.add_cycle(frame_, report_channel_);
  diag_window_.add_cycle(frame_, report_channel_);

  update_timing_.record(
    std::chrono::duration_cast<std::chrono::nanoseconds>(clock::now() - t0).count());

  if (diag_every_ > 0 && (cycles_ % diag_every_) == 0) {
    diag_msg_.header.stamp = time;
    publish_diagnostics();
  }
  // Structured status: periodically, and immediately (next cycle at the latest) when the
  // decision becomes more severe than what was last published (REJECT / SAFE_STOP).
  const bool escalated = status_window_.decision > published_decision_ &&
    status_window_.decision >= Decision::REJECT && cycles_ > last_status_cycle_ + 1;
  if ((status_every_ > 0 && (cycles_ % status_every_) == 0) || escalated) {
    publish_status(time);
  }
  return controller_interface::return_type::OK;
}

void SafetyController::publish_diagnostics()
{
  auto & st = diag_msg_.status[0];
  const bool stop = latched_ || last_decision_ == Decision::SAFE_STOP;
  st.level = stop ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
    last_decision_ == Decision::REJECT ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
    diagnostic_msgs::msg::DiagnosticStatus::OK;
  st.message.assign(stop ? "SAFE_STOP" : safety_interfaces::to_string(last_decision_));
  auto & v = st.values;
  v[K_DECISION].value.assign(safety_interfaces::to_string(last_decision_));
  v[K_LATCHED].value.assign(latched_ ? "true" : "false");
  // Most severe event of this diagnostics window (not sticky).
  const auto * we = diag_window_.worst();
  if (latched_ && we == nullptr) {
    v[K_LAST_EVENT].value.assign("LATCHED");
  } else {
    v[K_LAST_EVENT].value.assign(
      safety_interfaces::to_string(we ? we->code : EventCode::NONE));
  }
  set_value(v[K_LAST_EVENT_JOINT].value, "%.0f", we ? static_cast<double>(we->joint) : -1.0);
  diag_window_.reset(frame_.time);
  set_value(v[K_CYCLES].value, "%.0f", static_cast<double>(cycles_));
  set_value(v[K_MODIFY].value, "%.0f", static_cast<double>(count_modify_));
  set_value(v[K_REJECT].value, "%.0f", static_cast<double>(count_reject_));
  set_value(v[K_SAFE_STOP].value, "%.0f", static_cast<double>(count_safe_stop_));
  set_value(v[K_OVERRUNS].value, "%.0f", static_cast<double>(overruns_));
  set_value(v[K_WRITE_FAIL].value, "%.0f", static_cast<double>(write_failures_));
  set_value(v[K_UPD_P50].value, "%.1f", update_timing_.percentile_us(0.50));
  set_value(v[K_UPD_P95].value, "%.1f", update_timing_.percentile_us(0.95));
  set_value(v[K_UPD_P99].value, "%.1f", update_timing_.percentile_us(0.99));
  set_value(v[K_UPD_MAX].value, "%.1f", update_timing_.max_us());
  set_value(v[K_UPD_MEAN].value, "%.2f", update_timing_.mean_us());
  set_value(v[K_PER_P99].value, "%.0f", period_timing_.percentile_us(0.99));
  set_value(v[K_PER_MAX].value, "%.0f", period_timing_.max_us());
  set_value(v[K_INGRESS_SEQ].value, "%.0f", static_cast<double>(frame_.ingress.sequence));
  set_value(v[K_CMD_AGE].value, "%.1f",
    frame_.ingress.has_command ? (frame_.time - frame_.ingress.receipt_time) * 1e3 : -1.0);
  {
    // receipt - header.stamp of external commands since the previous diagnostics message
    const auto w = ingress_.take_latency_window();
    set_value(v[K_ING_LAT_MAX].value, "%.1f", w.max_s * 1e3);
    set_value(v[K_ING_LATE].value, "%.0f", static_cast<double>(w.late));
    set_value(v[K_ING_COUNT].value, "%.0f", static_cast<double>(w.count));
  }
  for (size_t i = 0; i < chain_.size(); ++i) {
    auto & h = chain_.timing(i);
    set_value(v[K_NUM_FIXED + 3 * i].value, "%.1f", h.percentile_us(0.99));
    set_value(v[K_NUM_FIXED + 3 * i + 1].value, "%.1f", h.max_us());
    set_value(v[K_NUM_FIXED + 3 * i + 2].value, "%.2f", h.mean_us());
  }
  if (diag_pub_) {std::ignore = diag_pub_->try_publish(diag_msg_);}
  if (status_pub_) {std::ignore = status_pub_->try_publish(diag_msg_);}
}

}  // namespace safety_controllers

PLUGINLIB_EXPORT_CLASS(
  safety_controllers::SafetyController, controller_interface::ChainableControllerInterface)
