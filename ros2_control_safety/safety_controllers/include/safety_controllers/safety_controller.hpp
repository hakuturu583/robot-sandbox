// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// SafetyController: a ros2_control ChainableControllerInterface plugin that sits between
// an upstream controller (e.g. JointTrajectoryController with
// `command_joints: [safety_controller/<joint>]`) and the hardware command interfaces.
//
//   upstream controller --> reference interfaces "<controller>/<joint>/<interface>"
//     --> SafetyFilterChain (ros/filters plugins) --> mandatory verification
//     --> Allow / Modify / Reject / SafeStop --> hardware command interfaces
//
// Hardware command interfaces are claimed exclusively by this controller (ResourceManager
// guarantees exclusivity). Upstream controllers can only be activated while this
// controller is active because its reference interfaces only exist then.

#ifndef SAFETY_CONTROLLERS__SAFETY_CONTROLLER_HPP_
#define SAFETY_CONTROLLERS__SAFETY_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "pluginlib/class_loader.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "safety_controllers/ingress_monitor.hpp"
#include "safety_controllers/latency_histogram.hpp"
#include "safety_controllers/safe_stop_strategy.hpp"
#include "safety_controllers/safety_filter_chain.hpp"
#include "safety_controllers/status_window.hpp"
#include "safety_msgs/msg/safety_status.hpp"
#include "safety_interfaces/safety_frame.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace safety_controllers
{

class SafetyController : public controller_interface::ChainableControllerInterface
{
public:
  SafetyController();
  ~SafetyController() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // --- accessors for tests / diagnostics
  safety_interfaces::Decision last_decision() const {return last_decision_;}
  bool safe_stop_latched() const {return latched_;}
  const safety_interfaces::SafetyFrame & frame() const {return frame_;}
  IngressMonitor & ingress() {return ingress_;}

protected:
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_reference_interfaces_list() override;
  bool on_set_chained_mode(bool chained_mode) override;
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Params
  {
    std::vector<std::string> joints;
    std::vector<std::string> command_interfaces;
    std::vector<std::string> state_interfaces;
    std::vector<std::string> mandatory_filters;
    std::string safe_stop_type;
    int max_consecutive_rejects = 10;
    bool latch_safe_stop = true;
    double reject_hold_tolerance = 0.0;  // <= 0: disabled
    double diagnostics_rate = 10.0;
    double status_rate = 10.0;
    double overrun_tolerance = 0.5;
    bool safe_stop_on_overrun = false;
    bool verify_model_limits = true;
    std::vector<IngressMonitor::Topic> ingress;
  };

  bool read_params(std::string & error);
  void read_state();
  /// Final, mandatory check of the commands about to be written. RT.
  bool verify(safety_interfaces::SafetyFrame & f, bool check_rate);
  bool fallback_is_valid(const safety_interfaces::SafetyFrame & f) const;
  void enter_safe_stop(bool latch);
  void write_commands();
  void publish_diagnostics();
  void init_diagnostics_message();
  void init_status_message();
  void publish_status(const rclcpp::Time & time);

  Params params_;
  safety_interfaces::RobotModel model_;
  safety_interfaces::SafetyFrame frame_;
  SafetyFilterChain chain_;
  std::unique_ptr<pluginlib::ClassLoader<SafeStopStrategy>> stop_loader_;
  std::shared_ptr<SafeStopStrategy> stop_strategy_;
  IngressMonitor ingress_;

  // state-interface index of position/velocity/effort for joint j (or -1)
  std::vector<int> state_pos_idx_, state_vel_idx_, state_eff_idx_;

  bool latched_ = false;
  bool in_safe_stop_ = false;
  int consecutive_rejects_ = 0;
  safety_interfaces::Decision last_decision_ = safety_interfaces::Decision::ALLOW;
  std::atomic<bool> reset_requested_{false};
  uint64_t cycles_ = 0;
  uint64_t count_modify_ = 0, count_reject_ = 0, count_safe_stop_ = 0, overruns_ = 0;
  uint64_t write_failures_ = 0;
  uint64_t diag_every_ = 10;
  uint64_t status_every_ = 10;
  int report_channel_ = 0;
  StatusWindow status_window_;   // structured status (~/safety_status)
  StatusWindow diag_window_;     // diagnostics (last_event of the window)
  safety_interfaces::Decision published_decision_ = safety_interfaces::Decision::ALLOW;
  uint64_t last_status_cycle_ = 0;
  LatencyHistogram update_timing_;
  LatencyHistogram period_timing_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  using DiagPub = realtime_tools::RealtimePublisher<diagnostic_msgs::msg::DiagnosticArray>;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_raw_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_raw_;
  std::unique_ptr<DiagPub> diag_pub_;
  std::unique_ptr<DiagPub> status_pub_;
  diagnostic_msgs::msg::DiagnosticArray diag_msg_;
  using StatusPub = realtime_tools::RealtimePublisher<safety_msgs::msg::SafetyStatus>;
  rclcpp::Publisher<safety_msgs::msg::SafetyStatus>::SharedPtr safety_status_raw_;
  std::unique_ptr<StatusPub> safety_status_pub_;
  safety_msgs::msg::SafetyStatus status_msg_;
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__SAFETY_CONTROLLER_HPP_
