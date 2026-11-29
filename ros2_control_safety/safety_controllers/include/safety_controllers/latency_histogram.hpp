// Copyright 2026 The robot-sandbox Authors
// SPDX-License-Identifier: Apache-2.0
//
// Fixed-size, allocation-free latency histogram for real-time code.
// 1 us buckets up to 1 ms, 100 us buckets up to 100 ms, plus an overflow bucket.

#ifndef SAFETY_CONTROLLERS__LATENCY_HISTOGRAM_HPP_
#define SAFETY_CONTROLLERS__LATENCY_HISTOGRAM_HPP_

#include <algorithm>
#include <array>
#include <cstdint>

namespace safety_controllers
{

class LatencyHistogram
{
public:
  static constexpr size_t kFine = 1000;    // 0..999 us, 1 us each
  static constexpr size_t kCoarse = 990;   // 1 ms .. 100 ms, 100 us each
  static constexpr size_t kBuckets = kFine + kCoarse + 1;

  void reset()
  {
    buckets_.fill(0);
    count_ = 0;
    max_ns_ = 0;
    sum_ns_ = 0;
  }

  void record(int64_t ns)
  {
    if (ns < 0) {ns = 0;}
    const uint64_t u = static_cast<uint64_t>(ns);
    const uint64_t us = u / 1000;
    size_t idx;
    if (us < kFine) {
      idx = static_cast<size_t>(us);
    } else {
      const uint64_t c = (us - kFine) / 100;
      idx = c < kCoarse ? kFine + static_cast<size_t>(c) : kBuckets - 1;
    }
    ++buckets_[idx];
    ++count_;
    sum_ns_ += u;
    max_ns_ = std::max(max_ns_, u);
  }

  uint64_t count() const {return count_;}
  double max_us() const {return static_cast<double>(max_ns_) * 1e-3;}
  double mean_us() const
  {
    return count_ ? static_cast<double>(sum_ns_) / static_cast<double>(count_) * 1e-3 : 0.0;
  }

  /// Upper edge of the bucket containing the p-quantile (0 < p <= 1), in microseconds.
  double percentile_us(double p) const
  {
    if (count_ == 0) {return 0.0;}
    const uint64_t target = static_cast<uint64_t>(p * static_cast<double>(count_) + 0.999999);
    uint64_t acc = 0;
    for (size_t i = 0; i < kBuckets; ++i) {
      acc += buckets_[i];
      if (acc >= target) {
        if (i < kFine) {return static_cast<double>(i + 1);}
        if (i < kBuckets - 1) {return static_cast<double>(kFine + (i - kFine + 1) * 100);}
        return max_us();
      }
    }
    return max_us();
  }

private:
  std::array<uint32_t, kBuckets> buckets_{};
  uint64_t count_ = 0;
  uint64_t max_ns_ = 0;
  uint64_t sum_ns_ = 0;
};

}  // namespace safety_controllers

#endif  // SAFETY_CONTROLLERS__LATENCY_HISTOGRAM_HPP_
