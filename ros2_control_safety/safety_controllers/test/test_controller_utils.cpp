// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "safety_controllers/ingress_monitor.hpp"
#include "safety_controllers/latency_histogram.hpp"

using safety_controllers::IngressMonitor;
using safety_controllers::LatencyHistogram;

TEST(LatencyHistogram, Percentiles)
{
  LatencyHistogram h;
  for (int i = 1; i <= 100; ++i) {h.record(i * 1000);}  // 1..100 us
  EXPECT_EQ(h.count(), 100u);
  EXPECT_NEAR(h.percentile_us(0.5), 51.0, 1.0);
  EXPECT_NEAR(h.percentile_us(0.99), 100.0, 1.0);
  EXPECT_DOUBLE_EQ(h.max_us(), 100.0);
  h.record(50'000'000);  // 50 ms -> coarse bucket
  EXPECT_DOUBLE_EQ(h.max_us(), 50000.0);
  h.record(500'000'000);  // overflow
  EXPECT_DOUBLE_EQ(h.percentile_us(1.0), 500000.0);
}

TEST(IngressMonitor, ParseStampLittleEndian)
{
  // CDR LE header + sec=1700000000 + nanosec=123456789 + payload
  const uint32_t sec = 1700000000u, nsec = 123456789u;
  std::vector<uint8_t> b = {0x00, 0x01, 0x00, 0x00};
  for (int i = 0; i < 4; ++i) {b.push_back(static_cast<uint8_t>((sec >> (8 * i)) & 0xff));}
  for (int i = 0; i < 4; ++i) {b.push_back(static_cast<uint8_t>((nsec >> (8 * i)) & 0xff));}
  b.push_back(0x42);
  int64_t ns = 0;
  ASSERT_TRUE(IngressMonitor::parse_stamp(b.data(), b.size(), ns));
  EXPECT_EQ(ns, 1700000000LL * 1000000000LL + 123456789LL);
}

TEST(IngressMonitor, ParseStampRejectsGarbage)
{
  int64_t ns = 0;
  std::vector<uint8_t> shortbuf = {0x00, 0x01, 0x00};
  EXPECT_FALSE(IngressMonitor::parse_stamp(shortbuf.data(), shortbuf.size(), ns));
  std::vector<uint8_t> badnsec = {0x00, 0x01, 0, 0, 1, 0, 0, 0, 0xff, 0xff, 0xff, 0xff};
  EXPECT_FALSE(IngressMonitor::parse_stamp(badnsec.data(), badnsec.size(), ns));
  EXPECT_FALSE(IngressMonitor::parse_stamp(nullptr, 0, ns));
}

TEST(IngressMonitor, RecordAndRead)
{
  IngressMonitor m;
  safety_interfaces::IngressInfo info;
  m.read(info);
  EXPECT_FALSE(info.has_command);
  m.record(2'000'000'000, 1'500'000'000);
  m.read(info);
  EXPECT_TRUE(info.has_command);
  EXPECT_DOUBLE_EQ(info.receipt_time, 2.0);
  EXPECT_DOUBLE_EQ(info.stamp_time, 1.5);
  EXPECT_EQ(info.stamp_ns, 1'500'000'000);
  EXPECT_EQ(info.sequence, 1u);
}

#include "safety_controllers/status_window.hpp"

TEST(StatusWindow, AggregatesAndDeduplicates)
{
  using safety_interfaces::Decision;
  using safety_interfaces::EventCode;
  safety_interfaces::RobotModel model;
  model.joints.resize(2);
  safety_interfaces::SafetyFrame f;
  safety_interfaces::allocate_frame(f, model, {"position"});
  safety_controllers::StatusWindow w;
  w.reset(1.0);
  for (int i = 0; i < 3; ++i) {
    f.status.clear();
    f.commands[0].reference = {0.0, -0.5};   // requested
    f.commands[0].previous = {0.0, 0.0};     // applied (clamped)
    f.status.report(Decision::MODIFY, EventCode::POSITION_LIMIT, 1);
    w.add_cycle(f, 0);
  }
  f.status.clear();
  w.add_cycle(f, 0);
  f.status.clear();
  f.status.report(Decision::REJECT, EventCode::NON_FINITE_COMMAND, 0);
  w.add_cycle(f, 0);
  EXPECT_EQ(w.cycles, 5u);
  EXPECT_EQ(w.modify_cycles, 3u);
  EXPECT_EQ(w.reject_cycles, 1u);
  EXPECT_EQ(w.decision, Decision::REJECT);
  ASSERT_EQ(w.num_events, 2u);
  EXPECT_EQ(w.events[0].code, EventCode::POSITION_LIMIT);
  EXPECT_EQ(w.events[0].count, 3u);
  EXPECT_DOUBLE_EQ(w.events[0].requested, -0.5);
  EXPECT_DOUBLE_EQ(w.events[0].applied, 0.0);
  ASSERT_NE(w.worst(), nullptr);
  EXPECT_EQ(w.worst()->code, EventCode::NON_FINITE_COMMAND);
  w.reset(2.0);
  EXPECT_EQ(w.num_events, 0u);
  EXPECT_EQ(w.worst(), nullptr);
}
