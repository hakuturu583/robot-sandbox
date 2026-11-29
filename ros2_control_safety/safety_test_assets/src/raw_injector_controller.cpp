// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// TEST ONLY: writes values received on ~/commands (std_msgs/Float64MultiArray) verbatim,
// including NaN/Inf, to its command interfaces every cycle. Used to verify that the
// SafetyController handles invalid upstream references (standard controllers such as
// ForwardCommandController already drop non-finite values).

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace safety_test_assets
{

class RawInjectorController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("interface_name", "position");
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration c{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & j : joints_) {c.names.push_back(j + "/" + iface_);}
    return c;
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    iface_ = get_node()->get_parameter("interface_name").as_string();
    sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands", 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr m) {
        box_.set(m->data);
        has_.store(true);
      });
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!has_.load()) {return controller_interface::return_type::OK;}
    box_.try_get([this](const std::vector<double> & v) {buf_ = v;});
    for (size_t i = 0; i < command_interfaces_.size() && i < buf_.size(); ++i) {
      std::ignore = command_interfaces_[i].set_value(buf_[i]);
    }
    return controller_interface::return_type::OK;
  }

private:
  std::vector<std::string> joints_;
  std::string iface_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
  realtime_tools::RealtimeThreadSafeBox<std::vector<double>> box_;
  std::vector<double> buf_;
  std::atomic<bool> has_{false};
};

}  // namespace safety_test_assets

PLUGINLIB_EXPORT_CLASS(
  safety_test_assets::RawInjectorController, controller_interface::ControllerInterface)
