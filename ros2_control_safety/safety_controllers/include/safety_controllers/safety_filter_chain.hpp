// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Safety filter chain.
//
// Uses the ros/filters parameter layout and loads standard
// filters::FilterBase<SafetyFrame> plugins with pluginlib, exactly like
// filters::FilterChain<SafetyFrame>:
//
//   <prefix>.filter1.name: finite
//   <prefix>.filter1.type: safety_filters/FiniteValueFilter
//   <prefix>.filter1.params.<x>: ...
//
// Minimal extensions over filters::FilterChain (documented in docs/architecture.md):
//   * in-place update (no frame copies in the control loop),
//   * per-filter execution time measurement,
//   * a failing filter (update() == false or exception) is never skipped: the chain
//     stops and reports FILTER_FAILURE / SAFE_STOP,
//   * the optional SafetyFilter::configure_model() hook is called after configure().

#ifndef SAFETY_CONTROLLERS__SAFETY_FILTER_CHAIN_HPP_
#define SAFETY_CONTROLLERS__SAFETY_FILTER_CHAIN_HPP_

#include <memory>
#include <string>
#include <vector>

#include "filters/filter_base.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "safety_controllers/latency_histogram.hpp"
#include "safety_interfaces/safety_filter.hpp"

namespace safety_controllers
{

class SafetyFilterChain
{
public:
  using Filter = filters::FilterBase<safety_interfaces::SafetyFrame>;

  SafetyFilterChain();
  ~SafetyFilterChain();

  /// Non-RT. Load and configure all filters. Returns false on any error
  /// (unknown plugin, bad parameters, model mismatch).
  bool configure(
    const std::string & prefix,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
    const safety_interfaces::RobotModel & model,
    const std::vector<std::string> & command_interfaces, std::string & error);

  /// Non-RT.
  void reset();
  void clear();

  /// RT. Returns false if a filter failed (the frame then carries SAFE_STOP).
  bool update(safety_interfaces::SafetyFrame & frame);

  size_t size() const {return filters_.size();}
  const std::string & name(size_t i) const {return names_[i];}
  const std::string & type(size_t i) const {return types_[i];}
  LatencyHistogram & timing(size_t i) {return timing_[i];}

private:
  std::unique_ptr<pluginlib::ClassLoader<Filter>> loader_;
  std::vector<std::shared_ptr<Filter>> filters_;
  std::vector<std::string> names_;
  std::vector<std::string> types_;
  std::vector<LatencyHistogram> timing_;
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__SAFETY_FILTER_CHAIN_HPP_
