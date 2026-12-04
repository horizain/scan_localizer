// Copyright 2026 horizain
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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <thread>
#include <utility>

namespace sloc
{

struct ReplayPacerConfig
{
  // <= 0.0: as-fast-as-possible (offline batch mode);
  // 1.0: 1x real-time hardware pacing; 2.0: 2x speed; 0.5: 0.5x slow-motion.
  double rate{0.0};
  // Clamp inter-event timestamp gaps larger than max_gap_s (s) to prevent stalls
  // on paused recordings or non-monotonic clock resets.
  double max_gap_s{2.0};
  // Lag (ms) above which a paced scan counts as a real-time deadline overrun.
  double overrun_warn_ms{5.0};
  // When true, drop a scan if wall clock is already past the next scan's due time,
  // simulating ROS 2 SensorDataQoS (KeepLast(1)) queue overwrite under CPU load.
  bool drop_late_scans{false};
};

struct ReplayPacerStats
{
  std::uint64_t paced_events{0};
  std::uint64_t paced_scans{0};
  std::uint64_t overruns{0};
  std::uint64_t gap_clamps{0};
  std::uint64_t dropped_late_scans{0};
  double total_slept_ms{0.0};
  double max_lag_ms{0.0};
  double sum_lag_ms{0.0};

  double mean_lag_ms() const
  {
    return paced_scans > 0u ? (sum_lag_ms / static_cast<double>(paced_scans)) : 0.0;
  }
};

// Drift-free monotonic pacer for simulating real-machine sensor arrival timing
// (Odom / IMU / LaserScan) during offline dataset replay.
class ReplayPacer
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using NowFn = std::function<TimePoint()>;
  using SleepUntilFn = std::function<void(TimePoint)>;

  explicit ReplayPacer(
    ReplayPacerConfig cfg = {},
    NowFn now_fn = nullptr,
    SleepUntilFn sleep_fn = nullptr)
  : cfg_(cfg),
    now_fn_(now_fn ? std::move(now_fn) : []() {return Clock::now();}),
    sleep_fn_(sleep_fn ? std::move(sleep_fn) :
      [](TimePoint tp) {std::this_thread::sleep_until(tp);})
  {}

  bool enabled() const {return cfg_.rate > 0.0 && std::isfinite(cfg_.rate);}
  double rate() const {return enabled() ? cfg_.rate : 0.0;}
  const ReplayPacerConfig & config() const {return cfg_;}
  const ReplayPacerStats & stats() const {return stats_;}

  // Wait until the scheduled wall-clock arrival time of an event at stamp_s.
  // Returns observed arrival lag in milliseconds (0.0 when on time or AFAP).
  double wait_for(double stamp_s, bool is_scan)
  {
    if (!enabled() || !std::isfinite(stamp_s)) {
      return 0.0;
    }

    const TimePoint now = now_fn_();
    if (!anchored_) {
      anchored_ = true;
      anchor_wall_ = now;
      anchor_data_s_ = stamp_s;
      last_data_s_ = stamp_s;
      ++stats_.paced_events;
      if (is_scan) {
        ++stats_.paced_scans;
      }
      return 0.0;
    }

    const double step_s = stamp_s - last_data_s_;
    if (step_s < -1e-6 || (cfg_.max_gap_s > 0.0 && step_s > cfg_.max_gap_s)) {
      // Re-anchor cleanly on backward jumps or long pauses.
      const double clamped_dt_s =
        (step_s > 0.0 && cfg_.max_gap_s > 0.0) ? cfg_.max_gap_s : 0.0;
      const TimePoint target = now + to_duration(clamped_dt_s / cfg_.rate);
      if (clamped_dt_s > 0.0) {
        sleep_fn_(target);
        stats_.total_slept_ms += (clamped_dt_s / cfg_.rate) * 1000.0;
      }
      anchor_wall_ = now_fn_();
      anchor_data_s_ = stamp_s;
      last_data_s_ = stamp_s;
      ++stats_.gap_clamps;
      ++stats_.paced_events;
      if (is_scan) {
        ++stats_.paced_scans;
      }
      return 0.0;
    }

    last_data_s_ = std::max(last_data_s_, stamp_s);
    const TimePoint due = due_time(stamp_s);
    ++stats_.paced_events;
    if (is_scan) {
      ++stats_.paced_scans;
    }

    if (now < due) {
      const double sleep_ms = std::chrono::duration<double, std::milli>(due - now).count();
      sleep_fn_(due);
      stats_.total_slept_ms += sleep_ms;
      return 0.0;
    }

    const double lag_ms = std::chrono::duration<double, std::milli>(now - due).count();
    if (is_scan) {
      stats_.sum_lag_ms += lag_ms;
      if (lag_ms > stats_.max_lag_ms) {
        stats_.max_lag_ms = lag_ms;
      }
      if (lag_ms > cfg_.overrun_warn_ms) {
        ++stats_.overruns;
      }
    }
    return lag_ms;
  }

  // Check if the current scan should be dropped because wall clock has already
  // passed the next scan's arrival time (KeepLast(1) real-machine drop simulation).
  bool should_drop_scan(double next_scan_stamp_s)
  {
    if (!enabled() || !cfg_.drop_late_scans || !anchored_ ||
      !std::isfinite(next_scan_stamp_s))
    {
      return false;
    }
    const double step_s = next_scan_stamp_s - last_data_s_;
    if (step_s <= 0.0 || (cfg_.max_gap_s > 0.0 && step_s > cfg_.max_gap_s)) {
      return false;
    }
    const TimePoint now = now_fn_();
    if (now >= due_time(next_scan_stamp_s)) {
      ++stats_.dropped_late_scans;
      return true;
    }
    return false;
  }

private:
  static Clock::duration to_duration(double seconds)
  {
    const auto ns = static_cast<std::int64_t>(std::llround(seconds * 1e9));
    return std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds(ns));
  }

  TimePoint due_time(double stamp_s) const
  {
    const double elapsed_data_s = std::max(0.0, stamp_s - anchor_data_s_);
    return anchor_wall_ + to_duration(elapsed_data_s / cfg_.rate);
  }

  ReplayPacerConfig cfg_;
  NowFn now_fn_;
  SleepUntilFn sleep_fn_;
  bool anchored_{false};
  TimePoint anchor_wall_{};
  double anchor_data_s_{0.0};
  double last_data_s_{0.0};
  ReplayPacerStats stats_{};
};

}  // namespace sloc
