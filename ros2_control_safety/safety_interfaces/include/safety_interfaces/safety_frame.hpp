// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Data types exchanged between the SafetyController and safety filter plugins.
//
// The SafetyFrame is the `T` of `filters::FilterBase<T>` / `filters::FilterChain<T>`.
// It is deliberately independent of any hardware plugin, transport (Dora, DDS) or
// runtime (OpenShell). It only depends on the robot model (joint names and limits).
//
// Real-time notes:
//  * All vectors are sized once in the non-real-time configure/activate path.
//  * Copy-assignment between two frames of identical shape does not allocate
//    (std::vector / std::string reuse their capacity), which matters because
//    filters::FilterChain copies frames between its internal buffers.

#ifndef SAFETY_INTERFACES__SAFETY_FRAME_HPP_
#define SAFETY_INTERFACES__SAFETY_FRAME_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "joint_limits/joint_limits.hpp"

namespace safety_interfaces
{

/// Safety decision. Ordered by severity: a frame's decision is the maximum of all
/// decisions reported by filters during one control cycle.
enum class Decision : uint8_t
{
  ALLOW = 0,      ///< Command is forwarded unchanged.
  MODIFY = 1,     ///< Command was changed into a safe value.
  REJECT = 2,     ///< Command is discarded for this cycle (conditional fallback is applied).
  SAFE_STOP = 3,  ///< Robot specific safe stop strategy is requested (latched).
};

inline const char * to_string(Decision d)
{
  switch (d) {
    case Decision::ALLOW: return "ALLOW";
    case Decision::MODIFY: return "MODIFY";
    case Decision::REJECT: return "REJECT";
    case Decision::SAFE_STOP: return "SAFE_STOP";
  }
  return "UNKNOWN";
}

/// Reason codes attached to safety events. Stable numeric values (used in diagnostics).
enum class EventCode : uint16_t
{
  NONE = 0,
  NON_FINITE_COMMAND = 1,
  NON_FINITE_STATE = 2,
  POSITION_LIMIT = 3,
  VELOCITY_LIMIT = 4,
  ACCELERATION_LIMIT = 5,
  EFFORT_LIMIT = 6,
  RATE_LIMIT = 7,
  WATCHDOG_TIMEOUT = 8,
  STALE_COMMAND = 9,
  FUTURE_COMMAND = 10,
  MISSING_STAMP = 11,
  TRACKING_ERROR = 12,
  FILTER_FAILURE = 13,
  VERIFICATION_FAILED = 14,
  REJECT_ESCALATION = 15,
  CYCLE_OVERRUN = 16,
  STATE_READ_FAILURE = 17,
  COMMAND_WRITE_FAILURE = 18,
  INVALID_FALLBACK = 19,
  LATCHED = 20,
};

inline const char * to_string(EventCode c)
{
  switch (c) {
    case EventCode::NONE: return "NONE";
    case EventCode::NON_FINITE_COMMAND: return "NON_FINITE_COMMAND";
    case EventCode::NON_FINITE_STATE: return "NON_FINITE_STATE";
    case EventCode::POSITION_LIMIT: return "POSITION_LIMIT";
    case EventCode::VELOCITY_LIMIT: return "VELOCITY_LIMIT";
    case EventCode::ACCELERATION_LIMIT: return "ACCELERATION_LIMIT";
    case EventCode::EFFORT_LIMIT: return "EFFORT_LIMIT";
    case EventCode::RATE_LIMIT: return "RATE_LIMIT";
    case EventCode::WATCHDOG_TIMEOUT: return "WATCHDOG_TIMEOUT";
    case EventCode::STALE_COMMAND: return "STALE_COMMAND";
    case EventCode::FUTURE_COMMAND: return "FUTURE_COMMAND";
    case EventCode::MISSING_STAMP: return "MISSING_STAMP";
    case EventCode::TRACKING_ERROR: return "TRACKING_ERROR";
    case EventCode::FILTER_FAILURE: return "FILTER_FAILURE";
    case EventCode::VERIFICATION_FAILED: return "VERIFICATION_FAILED";
    case EventCode::REJECT_ESCALATION: return "REJECT_ESCALATION";
    case EventCode::CYCLE_OVERRUN: return "CYCLE_OVERRUN";
    case EventCode::STATE_READ_FAILURE: return "STATE_READ_FAILURE";
    case EventCode::COMMAND_WRITE_FAILURE: return "COMMAND_WRITE_FAILURE";
    case EventCode::INVALID_FALLBACK: return "INVALID_FALLBACK";
    case EventCode::LATCHED: return "LATCHED";
  }
  return "UNKNOWN";
}

/// Kind of a command interface, derived from the standard ros2_control interface names
/// (hardware_interface::HW_IF_POSITION, ...).
enum class InterfaceType : uint8_t
{
  POSITION = 0,
  VELOCITY = 1,
  ACCELERATION = 2,
  EFFORT = 3,
  OTHER = 4,
};

inline InterfaceType interface_type_from_name(const std::string & name)
{
  if (name == "position") {return InterfaceType::POSITION;}
  if (name == "velocity") {return InterfaceType::VELOCITY;}
  if (name == "acceleration") {return InterfaceType::ACCELERATION;}
  if (name == "effort") {return InterfaceType::EFFORT;}
  return InterfaceType::OTHER;
}

/// Static, per-joint model information. Built once (non-RT) from URDF, the
/// <ros2_control> tag and joint_limits parameters (see safety_model).
struct JointModel
{
  std::string name;
  joint_limits::JointLimits limits;
  bool continuous = false;
};

/// Static robot model shared (read-only) by all filters.
struct RobotModel
{
  std::vector<JointModel> joints;
  /// Full robot description, for filters that need geometry (collision, workspace ...).
  std::string robot_description;

  size_t size() const {return joints.size();}
};

/// Measured robot state for the joints handled by the SafetyController.
struct RobotState
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
  bool has_position = false;
  bool has_velocity = false;
  bool has_effort = false;
};

/// One commanded quantity (e.g. "position") for every joint.
struct CommandChannel
{
  InterfaceType type = InterfaceType::OTHER;
  std::string interface_name;
  /// Candidate command. Filters modify this in place.
  std::vector<double> value;
  /// Raw reference as received from the upstream controller (never modified by filters).
  std::vector<double> reference;
  /// Last command that was actually written to the hardware command interface.
  std::vector<double> previous;
};

/// Information about the latest *external* command, recorded by a trusted ingress
/// monitor (not the control loop). Times are in seconds on the controller clock.
struct IngressInfo
{
  bool has_command = false;   ///< At least one external command was received.
  double receipt_time = 0.0;  ///< When the latest command was received by the trusted side.
  double stamp_time = 0.0;    ///< header.stamp of the latest command, 0 if not available.
  uint64_t sequence = 0;      ///< Number of commands received so far.
  int64_t stamp_ns = 0;       ///< Exact header.stamp [ns] (for correlation; 0 if unknown).
};

struct SafetyEvent
{
  Decision decision = Decision::ALLOW;
  EventCode code = EventCode::NONE;
  int32_t joint_index = -1;    ///< -1 if the event is not joint specific.
  int32_t filter_index = -1;   ///< Index in the filter chain, -1 for controller level.
  double value = 0.0;          ///< Offending value (optional, for diagnostics).
};

/// Accumulated safety status of one control cycle.
struct SafetyStatus
{
  static constexpr size_t kMaxEvents = 32;

  Decision decision = Decision::ALLOW;
  std::array<SafetyEvent, kMaxEvents> events{};
  size_t num_events = 0;
  size_t dropped_events = 0;

  void clear()
  {
    decision = Decision::ALLOW;
    num_events = 0;
    dropped_events = 0;
  }

  /// Report an event. Never allocates. The cycle decision becomes the most severe one.
  void report(
    Decision d, EventCode code, int32_t joint_index = -1, int32_t filter_index = -1,
    double value = 0.0)
  {
    decision = std::max(decision, d);
    if (num_events < kMaxEvents) {
      events[num_events++] = SafetyEvent{d, code, joint_index, filter_index, value};
    } else {
      ++dropped_events;
    }
  }

  bool has(EventCode code) const
  {
    for (size_t i = 0; i < num_events; ++i) {
      if (events[i].code == code) {return true;}
    }
    return false;
  }
};

/// The data type flowing through the safety filter chain.
struct SafetyFrame
{
  /// Static model; owned by the SafetyController, valid while the controller is configured.
  const RobotModel * model = nullptr;

  double time = 0.0;            ///< Controller time of this cycle [s].
  double control_period = 0.0;  ///< Measured period of this cycle [s].
  double nominal_period = 0.0;  ///< 1 / update_rate [s].
  uint64_t cycle = 0;

  RobotState state;
  std::vector<CommandChannel> commands;
  IngressInfo ingress;
  SafetyStatus status;

  /// Index of the filter currently being executed (set by the chain).
  int32_t current_filter = -1;

  CommandChannel * find(InterfaceType t)
  {
    for (auto & c : commands) {
      if (c.type == t) {return &c;}
    }
    return nullptr;
  }
  const CommandChannel * find(InterfaceType t) const
  {
    for (const auto & c : commands) {
      if (c.type == t) {return &c;}
    }
    return nullptr;
  }

  size_t num_joints() const {return model ? model->size() : state.position.size();}

  /// Convenience helper for filters.
  void report(Decision d, EventCode code, int32_t joint = -1, double value = 0.0)
  {
    status.report(d, code, joint, current_filter, value);
  }

  /// The period filters should use for rate computations: the measured period when it is
  /// plausible, otherwise the nominal one.
  double dt() const
  {
    if (control_period > 0.0 && std::isfinite(control_period)) {return control_period;}
    return nominal_period;
  }
};

/// Allocate a frame for `model` with the given command interface names. Non-RT.
inline void allocate_frame(
  SafetyFrame & frame, const RobotModel & model,
  const std::vector<std::string> & command_interfaces)
{
  const size_t n = model.size();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  frame.model = &model;
  frame.state.position.assign(n, nan);
  frame.state.velocity.assign(n, nan);
  frame.state.effort.assign(n, nan);
  frame.commands.clear();
  frame.commands.reserve(command_interfaces.size());
  for (const auto & name : command_interfaces) {
    CommandChannel c;
    c.type = interface_type_from_name(name);
    c.interface_name = name;
    c.value.assign(n, nan);
    c.reference.assign(n, nan);
    c.previous.assign(n, nan);
    frame.commands.push_back(std::move(c));
  }
  frame.status.clear();
}

}  // namespace safety_interfaces

#endif  // SAFETY_INTERFACES__SAFETY_FRAME_HPP_
