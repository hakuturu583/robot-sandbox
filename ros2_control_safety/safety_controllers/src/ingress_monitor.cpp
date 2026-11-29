// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_controllers/ingress_monitor.hpp"

#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/serialized_message.hpp"

namespace safety_controllers
{

bool IngressMonitor::parse_stamp(const uint8_t * data, size_t len, int64_t & stamp_ns)
{
  // CDR encapsulation header: [0x00, 0x00|0x01 (BE|LE), options(2)], then the payload.
  // std_msgs/Header starts with builtin_interfaces/Time {int32 sec; uint32 nanosec}.
  if (data == nullptr || len < 12 || data[0] != 0x00 || data[1] > 0x01) {return false;}
  const bool little = data[1] == 0x01;
  auto rd32 = [&](size_t off) {
      uint32_t v;
      if (little) {
        v = static_cast<uint32_t>(data[off]) | (static_cast<uint32_t>(data[off + 1]) << 8) |
          (static_cast<uint32_t>(data[off + 2]) << 16) |
          (static_cast<uint32_t>(data[off + 3]) << 24);
      } else {
        v = (static_cast<uint32_t>(data[off]) << 24) |
          (static_cast<uint32_t>(data[off + 1]) << 16) |
          (static_cast<uint32_t>(data[off + 2]) << 8) | static_cast<uint32_t>(data[off + 3]);
      }
      return v;
    };
  const int32_t sec = static_cast<int32_t>(rd32(4));
  const uint32_t nsec = rd32(8);
  if (nsec >= 1000000000u || sec < 0) {return false;}
  stamp_ns = static_cast<int64_t>(sec) * 1000000000LL + static_cast<int64_t>(nsec);
  return true;
}

void IngressMonitor::record(int64_t receipt_ns, int64_t stamp_ns)
{
  if (stamp_ns > 0) {
    const int64_t lat = receipt_ns - stamp_ns;
    int64_t cur = lat_max_ns_.load(std::memory_order_relaxed);
    while (lat > cur && !lat_max_ns_.compare_exchange_weak(cur, lat)) {}
    if (lat > 100'000'000) {lat_late_.fetch_add(1, std::memory_order_relaxed);}
    lat_count_.fetch_add(1, std::memory_order_relaxed);
  }
  stamp_ns_.store(stamp_ns, std::memory_order_relaxed);
  receipt_ns_.store(receipt_ns, std::memory_order_relaxed);
  sequence_.fetch_add(1, std::memory_order_release);
}

bool IngressMonitor::start(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
  const std::vector<Topic> & topics, std::string & error)
{
  stop();
  auto clock = node->get_clock();
  for (const auto & t : topics) {
    if (t.name.empty() || t.type.empty()) {
      error = "ingress topic and type must be non-empty";
      return false;
    }
    const bool stamped = t.stamped;
    try {
      auto sub = node->create_generic_subscription(
        t.name, t.type, rclcpp::QoS(10).reliable(),
        [this, clock, stamped](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
          const int64_t now = clock->now().nanoseconds();
          int64_t stamp = 0;
          if (stamped) {
            const auto & raw = msg->get_rcl_serialized_message();
            if (!parse_stamp(raw.buffer, raw.buffer_length, stamp)) {stamp = 0;}
          }
          record(now, stamp);
        });
      subs_.push_back(sub);
    } catch (const std::exception & e) {
      error = "failed to subscribe to ingress topic '" + t.name + "' (" + t.type + "): " +
        e.what();
      stop();
      return false;
    }
  }
  return true;
}

void IngressMonitor::stop()
{
  subs_.clear();
}

void IngressMonitor::clear_history()
{
  receipt_ns_.store(0);
  stamp_ns_.store(0);
  sequence_.store(0);
}

IngressMonitor::LatencyWindow IngressMonitor::take_latency_window()
{
  LatencyWindow w;
  w.max_s = static_cast<double>(lat_max_ns_.exchange(0)) * 1e-9;
  w.late = lat_late_.exchange(0);
  w.count = lat_count_.exchange(0);
  return w;
}

void IngressMonitor::read(safety_interfaces::IngressInfo & out) const
{
  const uint64_t seq = sequence_.load(std::memory_order_acquire);
  out.sequence = seq;
  out.has_command = seq > 0;
  out.receipt_time = static_cast<double>(receipt_ns_.load(std::memory_order_relaxed)) * 1e-9;
  out.stamp_ns = stamp_ns_.load(std::memory_order_relaxed);
  out.stamp_time = static_cast<double>(out.stamp_ns) * 1e-9;
}

}  // namespace safety_controllers
