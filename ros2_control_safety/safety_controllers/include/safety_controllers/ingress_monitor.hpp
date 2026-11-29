// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Trusted command ingress monitor.
//
// Records when external commands actually arrive (receipt time on the trusted side) and
// their header stamp, independently of the control loop and of the upstream controller.
// It subscribes with rclcpp::GenericSubscription, so it does not depend on message types:
// for messages whose first field is std_msgs/Header (JointTrajectory, PoseStamped,
// TwistStamped, ...) the stamp is read from the first 8 bytes of the CDR payload.
// The real-time loop reads the values through lock-free atomics.

#ifndef SAFETY_CONTROLLERS__INGRESS_MONITOR_HPP_
#define SAFETY_CONTROLLERS__INGRESS_MONITOR_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/generic_subscription.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "safety_interfaces/safety_frame.hpp"

namespace safety_controllers
{

class IngressMonitor
{
public:
  struct Topic
  {
    std::string name;
    std::string type;
    bool stamped = true;
  };

  /// Non-RT.
  bool start(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node,
    const std::vector<Topic> & topics, std::string & error);
  void stop();
  void clear_history();

  /// RT-safe (lock free).
  void read(safety_interfaces::IngressInfo & out) const;

  /// Exposed for testing: parse the header stamp from a CDR serialized message.
  static bool parse_stamp(const uint8_t * data, size_t len, int64_t & stamp_ns);

  /// Exposed for testing: record a command received at `receipt_ns`.
  void record(int64_t receipt_ns, int64_t stamp_ns);

  size_t num_topics() const {return subs_.size();}

  /// Latency (receipt - header stamp) statistics since the last call; lock free.
  /// Returns {max latency [s], number of commands later than 100 ms, count}.
  struct LatencyWindow
  {
    double max_s = 0.0;
    uint64_t late = 0;
    uint64_t count = 0;
  };
  LatencyWindow take_latency_window();

private:
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subs_;
  std::atomic<int64_t> receipt_ns_{0};
  std::atomic<int64_t> stamp_ns_{0};
  std::atomic<uint64_t> sequence_{0};
  std::atomic<int64_t> lat_max_ns_{0};
  std::atomic<uint64_t> lat_late_{0};
  std::atomic<uint64_t> lat_count_{0};
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__INGRESS_MONITOR_HPP_
