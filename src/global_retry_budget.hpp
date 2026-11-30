#pragma once
#include "scan_slam/matchers.hpp"
namespace sloc::detail {
// A timed-out search can still return a valid but weak candidate. Keep backing
// off until a candidate actually transitions to accepted TRACKING.
inline int timeout_streak_after_result(int previous, const GlobalResult & result)
{
  return result.timed_out ? (previous < 4 ? previous + 1 : 4) : previous;
}
}
