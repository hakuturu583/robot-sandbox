// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Accumulates the outcome of the control cycles of one status window (allocation free):
// most severe decision, per-decision cycle counts, and events deduplicated per
// (code, joint) with the requested (reference) and applied (written) values.

#ifndef SAFETY_CONTROLLERS__STATUS_WINDOW_HPP_
#define SAFETY_CONTROLLERS__STATUS_WINDOW_HPP_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "safety_interfaces/safety_frame.hpp"

namespace safety_controllers
{

class StatusWindow
{
public:
  static constexpr size_t kMaxEvents = 32;

  struct Event
  {
    safety_interfaces::Decision decision = safety_interfaces::Decision::ALLOW;
    safety_interfaces::EventCode code = safety_interfaces::EventCode::NONE;
    int32_t joint = -1;
    double requested = std::numeric_limits<double>::quiet_NaN();
    double applied = std::numeric_limits<double>::quiet_NaN();
    uint32_t count = 0;
  };

  void reset(double start_time)
  {
    start = start_time;
    decision = safety_interfaces::Decision::ALLOW;
    cycles = modify_cycles = reject_cycles = safe_stop_cycles = 0;
    num_events = 0;
    dropped = 0;
  }

  /// Add one control cycle. Call after the commands were written, so that for the
  /// reported channel `reference` is the requested and `previous` the applied value.
  void add_cycle(const safety_interfaces::SafetyFrame & f, int channel)
  {
    using safety_interfaces::Decision;
    const Decision d = f.status.decision;
    decision = std::max(decision, d);
    ++cycles;
    if (d == Decision::MODIFY) {++modify_cycles;}
    if (d == Decision::REJECT) {++reject_cycles;}
    if (d == Decision::SAFE_STOP) {++safe_stop_cycles;}
    for (size_t i = 0; i < f.status.num_events; ++i) {
      const auto & e = f.status.events[i];
      Event * slot = nullptr;
      for (size_t k = 0; k < num_events; ++k) {
        if (events[k].code == e.code && events[k].joint == e.joint_index) {slot = &events[k];}
      }
      if (slot == nullptr) {
        if (num_events == kMaxEvents) {
          ++dropped;
          continue;
        }
        slot = &events[num_events++];
        *slot = Event{};
        slot->code = e.code;
        slot->joint = e.joint_index;
      }
      slot->decision = std::max(slot->decision, e.decision);
      ++slot->count;
      if (channel >= 0 && e.joint_index >= 0 &&
        static_cast<size_t>(channel) < f.commands.size())
      {
        const auto & ch = f.commands[static_cast<size_t>(channel)];
        const auto j = static_cast<size_t>(e.joint_index);
        if (j < ch.reference.size()) {
          slot->requested = ch.reference[j];
          slot->applied = ch.previous[j];
        }
      }
    }
  }

  /// Most severe event of the window (NONE if none).
  const Event * worst() const
  {
    const Event * w = nullptr;
    for (size_t i = 0; i < num_events; ++i) {
      if (events[i].code == safety_interfaces::EventCode::LATCHED && num_events > 1) {continue;}
      if (w == nullptr || events[i].decision > w->decision) {w = &events[i];}
    }
    return w;
  }

  double start = 0.0;
  safety_interfaces::Decision decision = safety_interfaces::Decision::ALLOW;
  uint32_t cycles = 0, modify_cycles = 0, reject_cycles = 0, safe_stop_cycles = 0;
  std::array<Event, kMaxEvents> events{};
  size_t num_events = 0;
  size_t dropped = 0;
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__STATUS_WINDOW_HPP_
