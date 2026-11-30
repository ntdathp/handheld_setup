// Copyright 2026 handheld_setup contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef SPINNAKER_CAMERA_DRIVER__CLOCK_REFERENCE_HPP_
#define SPINNAKER_CAMERA_DRIVER__CLOCK_REFERENCE_HPP_

#include <cstdint>
#include <limits>
#include <vector>

namespace spinnaker_camera_driver
{
struct ClockLatchSample
{
  uint64_t count;
  uint64_t beforeNs;
  uint64_t afterNs;
  uint64_t steadyNs;
};

// Some models expose nanoseconds directly; others expose a device tick count.
// Do not infer this from TimestampIncrement alone (it may describe resolution).
// The measured counter rate must uniquely select the conversion to SDK ns.
inline uint64_t latchNanosecondsPerCount(
  const std::vector<ClockLatchSample> & samples, uint64_t timestampIncrement)
{
  if (samples.size() < 2 || timestampIncrement == 0) {
    return 0;
  }
  const auto & first = samples.front();
  const auto & last = samples.back();
  if (last.count <= first.count || last.beforeNs <= first.afterNs ||
    last.steadyNs <= first.steadyNs)
  {
    return 0;
  }
  const uint64_t hostSpan = last.beforeNs - first.beforeNs;
  const uint64_t steadySpan = last.steadyNs - first.steadyNs;
  if ((hostSpan > steadySpan ? hostSpan - steadySpan : steadySpan - hostSpan) > 100000) {
    return 0;  // Wall-clock step between commands, including the wait interval.
  }
  const uint64_t delta = last.count - first.count;
  const uint64_t tolerance = 100000 + hostSpan / 5000;  // 100 us + 200 ppm
  const uint64_t minimum = last.beforeNs - first.afterNs;
  const uint64_t low = minimum > tolerance ? minimum - tolerance : 0;
  const uint64_t high = last.afterNs - first.beforeNs + tolerance;
  uint64_t selected = 0;
  for (uint64_t scale : {uint64_t(1), timestampIncrement}) {
    if (scale == selected || delta > std::numeric_limits<uint64_t>::max() / scale) {
      continue;
    }
    const uint64_t duration = delta * scale;
    if (low <= duration && duration <= high) {
      if (selected != 0) {
        return 0;  // More than one physically plausible clock unit.
      }
      selected = scale;
    }
  }
  return selected;
}
}  // namespace spinnaker_camera_driver
#endif  // SPINNAKER_CAMERA_DRIVER__CLOCK_REFERENCE_HPP_
