// Copyright 2026 handheld_setup contributors
// SPDX-License-Identifier: Apache-2.0
#ifdef NDEBUG
#undef NDEBUG  // Keep the checks active in the repository's Release builds.
#endif
#include <cassert>
#include <cstdint>
#include <spinnaker_camera_driver/clock_reference.hpp>
#include <vector>

int main()
{
  using spinnaker_camera_driver::ClockLatchSample;
  using spinnaker_camera_driver::latchNanosecondsPerCount;
  const uint64_t base = 1000000000000;
  const std::vector<ClockLatchSample> nanoseconds = {
    {200000000000, base, base + 1000000, 1000000000},
    {200080000000, base + 80000000, base + 81000000, 1080000000}};
  // TimestampIncrement=8 may describe 8ns resolution, not a conversion factor.
  assert(latchNanosecondsPerCount(nanoseconds, 8) == 1);
  assert(latchNanosecondsPerCount(nanoseconds, 1) == 1);
  auto ticks = nanoseconds;
  for (auto & sample : ticks) {
    sample.count /= 8;
  }
  assert(latchNanosecondsPerCount(ticks, 8) == 8);
  auto clockStep = nanoseconds;
  clockStep.back().beforeNs += 5000000;
  clockStep.back().afterNs += 5000000;
  assert(latchNanosecondsPerCount(clockStep, 8) == 0);
  auto reset = nanoseconds;
  reset.back().count = 1;
  assert(latchNanosecondsPerCount(reset, 8) == 0);
  const std::vector<ClockLatchSample> ambiguous = {
    {1000, base, base + 100000000, 1000000000},
    {150001000, base + 200000000, base + 1500000000, 1200000000}};
  assert(latchNanosecondsPerCount(ambiguous, 8) == 0);
  assert(latchNanosecondsPerCount({}, 8) == 0);
  assert(latchNanosecondsPerCount(nanoseconds, 0) == 0);
  return 0;
}
