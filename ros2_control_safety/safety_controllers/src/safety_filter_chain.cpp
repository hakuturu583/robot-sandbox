// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include "safety_controllers/safety_filter_chain.hpp"

#include <chrono>
#include <exception>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/logging.hpp"

namespace safety_controllers
{

using safety_interfaces::Decision;
using safety_interfaces::EventCode;

SafetyFilterChain::SafetyFilterChain()
: loader_(std::make_unique<pluginlib::ClassLoader<Filter>>(
      "filters", safety_interfaces::kFilterBaseClassName))
{
}

SafetyFilterChain::~SafetyFilterChain()
{
  clear();
}

void SafetyFilterChain::clear()
{
  // Destroy filters before the class loader unloads their libraries.
  filters_.clear();
  names_.clear();
  types_.clear();
  timing_.clear();
}

namespace
{
bool get_string(
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
  const std::string & name, std::string & out)
{
  if (!params->has_parameter(name)) {
    const auto & ov = params->get_parameter_overrides();
    if (ov.find(name) == ov.end()) {return false;}
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    params->declare_parameter(name, ov.at(name), d);
  }
  const auto p = params->get_parameter(name);
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {return false;}
  out = p.as_string();
  return true;
}
}  // namespace

bool SafetyFilterChain::configure(
  const std::string & prefix,
  const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & params,
  const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging,
  const safety_interfaces::RobotModel & model,
  const std::vector<std::string> & command_interfaces, std::string & error)
{
  clear();
  const auto logger = logging->get_logger();

  // Collect every filterN index mentioned in the parameters to detect gaps: a missing
  // filter must never be skipped silently.
  std::set<int> indices;
  const std::regex re("^" + std::regex_replace(prefix, std::regex(R"([.])"), R"(\.)") +
    R"(\.filter([0-9]+)\..*)");
  for (const auto & kv : params->get_parameter_overrides()) {
    std::smatch m;
    if (std::regex_match(kv.first, m, re)) {indices.insert(std::stoi(m[1].str()));}
  }
  if (indices.empty()) {
    error = "no filters configured under '" + prefix + "'";
    return false;
  }
  int expected = 1;
  for (int i : indices) {
    if (i != expected) {
      error = "filter chain '" + prefix + "' must be numbered filter1..filterN without gaps "
        "(missing filter" + std::to_string(expected) + ")";
      return false;
    }
    ++expected;
  }

  std::set<std::string> seen_names;
  for (int i : indices) {
    const std::string base = prefix + ".filter" + std::to_string(i);
    std::string name, type;
    if (!get_string(params, base + ".name", name) || name.empty()) {
      error = base + ".name is missing";
      return false;
    }
    if (!get_string(params, base + ".type", type) || type.empty()) {
      error = base + ".type is missing";
      return false;
    }
    if (!seen_names.insert(name).second) {
      error = "duplicate filter name '" + name + "'";
      return false;
    }
    std::shared_ptr<Filter> f;
    try {
      f = loader_->createSharedInstance(type);
    } catch (const std::exception & e) {
      error = "failed to load filter plugin '" + type + "': " + e.what();
      return false;
    }
    if (!f->configure(base + ".params", name, logging, params)) {
      error = "failed to configure filter '" + name + "' (" + type + ")";
      return false;
    }
    if (auto * sf = dynamic_cast<safety_interfaces::SafetyFilter *>(f.get())) {
      if (!sf->configure_model(model, command_interfaces)) {
        error = "filter '" + name + "' (" + type + ") rejected the robot model / configuration";
        return false;
      }
    } else {
      RCLCPP_WARN(
        logger, "Filter '%s' (%s) is a plain FilterBase<SafetyFrame>; configure_model() not "
        "available", name.c_str(), type.c_str());
    }
    RCLCPP_INFO(logger, "Loaded safety filter %d: %s (%s)", i, name.c_str(), type.c_str());
    filters_.push_back(f);
    names_.push_back(name);
    types_.push_back(type);
  }
  timing_.assign(filters_.size(), LatencyHistogram{});
  return true;
}

void SafetyFilterChain::reset()
{
  for (auto & f : filters_) {
    if (auto * sf = dynamic_cast<safety_interfaces::SafetyFilter *>(f.get())) {sf->reset();}
  }
}

bool SafetyFilterChain::update(safety_interfaces::SafetyFrame & frame)
{
  using clock = std::chrono::steady_clock;
  for (size_t i = 0; i < filters_.size(); ++i) {
    frame.current_filter = static_cast<int32_t>(i);
    const auto t0 = clock::now();
    bool ok = false;
    try {
      ok = filters_[i]->update(frame, frame);
    } catch (...) {
      ok = false;
    }
    timing_[i].record(std::chrono::duration_cast<std::chrono::nanoseconds>(
        clock::now() - t0).count());
    if (!ok) {
      frame.report(Decision::SAFE_STOP, EventCode::FILTER_FAILURE);
      frame.current_filter = -1;
      return false;
    }
  }
  frame.current_filter = -1;
  return true;
}

}  // namespace safety_controllers
