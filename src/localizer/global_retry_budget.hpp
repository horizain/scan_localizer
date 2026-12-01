// Copyright 2026 ruijianding
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "scan_slam/matching/matchers.hpp"

namespace sloc::detail
{

// A timed-out search can still return a valid but weak candidate. Keep backing
// off until a candidate actually transitions to accepted TRACKING.
inline int timeout_streak_after_result(int previous, const GlobalResult & result)
{
  return result.timed_out ? (previous < 4 ? previous + 1 : 4) : previous;
}

}  // namespace sloc::detail
