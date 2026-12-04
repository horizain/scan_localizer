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

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

#include "scan_slam/common/replay_pacer.hpp"

namespace
{

using sloc::ReplayPacer;
using sloc::ReplayPacerConfig;
using Clock = ReplayPacer::Clock;
using TimePoint = ReplayPacer::TimePoint;

TimePoint ms_point(std::int64_t ms)
{
  return TimePoint(std::chrono::milliseconds(ms));
}

TEST(ReplayPacerTest, DisabledModeIsNoOp)
{
  ReplayPacerConfig cfg;
  cfg.rate = 0.0;
  ReplayPacer pacer(cfg);

  EXPECT_FALSE(pacer.enabled());
  EXPECT_DOUBLE_EQ(pacer.wait_for(10.0, true), 0.0);
  EXPECT_DOUBLE_EQ(pacer.wait_for(20.0, true), 0.0);
  EXPECT_FALSE(pacer.should_drop_scan(20.1));
  EXPECT_EQ(pacer.stats().paced_events, 0u);
  EXPECT_EQ(pacer.stats().overruns, 0u);
}

TEST(ReplayPacerTest, PacesInterleavedEventsAtConfiguredRate)
{
  TimePoint fake_now = ms_point(1000);
  int sleep_calls = 0;

  ReplayPacerConfig cfg;
  cfg.rate = 2.0;  // 2x real-time: 100ms data interval -> 50ms wall interval
  ReplayPacer pacer(
    cfg,
    [&]() {return fake_now;},
    [&](TimePoint tp) {
      ++sleep_calls;
      fake_now = tp;
    });

  EXPECT_TRUE(pacer.enabled());
  EXPECT_DOUBLE_EQ(pacer.wait_for(100.00, false), 0.0);  // IMU anchor
  EXPECT_EQ(sleep_calls, 0);

  // IMU +20ms data -> +10ms wall
  EXPECT_DOUBLE_EQ(pacer.wait_for(100.02, false), 0.0);
  EXPECT_EQ(sleep_calls, 1);
  EXPECT_EQ(fake_now, ms_point(1010));

  // Scan +100ms from anchor -> +50ms wall from 1000ms = 1050ms
  EXPECT_DOUBLE_EQ(pacer.wait_for(100.10, true), 0.0);
  EXPECT_EQ(sleep_calls, 2);
  EXPECT_EQ(fake_now, ms_point(1050));
  EXPECT_EQ(pacer.stats().paced_events, 3u);
  EXPECT_EQ(pacer.stats().paced_scans, 1u);
  EXPECT_EQ(pacer.stats().overruns, 0u);
  EXPECT_NEAR(pacer.stats().total_slept_ms, 50.0, 1e-3);
}

TEST(ReplayPacerTest, DetectsOverrunsAndDropsLateScans)
{
  TimePoint fake_now = ms_point(5000);

  ReplayPacerConfig cfg;
  cfg.rate = 1.0;
  cfg.overrun_warn_ms = 5.0;
  cfg.drop_late_scans = true;
  ReplayPacer pacer(
    cfg,
    [&]() {return fake_now;},
    [&](TimePoint tp) {fake_now = tp;});

  // Scan 0 at t=0.0s -> anchored at 5000ms
  EXPECT_DOUBLE_EQ(pacer.wait_for(0.0, true), 0.0);

  // Processing Scan 0 took 130ms, so wall clock is now 5130ms.
  // Scan 1 was due at 5100ms (t=0.1s), Scan 2 is due at 5200ms (t=0.2s).
  fake_now = ms_point(5130);
  EXPECT_FALSE(pacer.should_drop_scan(0.2));  // 5130 < 5200, still process Scan 1
  const double lag = pacer.wait_for(0.1, true);
  EXPECT_NEAR(lag, 30.0, 1e-3);
  EXPECT_EQ(pacer.stats().overruns, 1u);
  EXPECT_NEAR(pacer.stats().max_lag_ms, 30.0, 1e-3);

  // Processing Scan 1 stalled until 5350ms, past Scan 3 (t=0.3s -> 5300ms).
  fake_now = ms_point(5350);
  EXPECT_TRUE(pacer.should_drop_scan(0.3));
  EXPECT_EQ(pacer.stats().dropped_late_scans, 1u);
}

TEST(ReplayPacerTest, ClampsAbnormalTimestampGapAndBackwardJump)
{
  TimePoint fake_now = ms_point(1000);

  ReplayPacerConfig cfg;
  cfg.rate = 1.0;
  cfg.max_gap_s = 0.5;
  ReplayPacer pacer(
    cfg,
    [&]() {return fake_now;},
    [&](TimePoint tp) {fake_now = tp;});

  EXPECT_DOUBLE_EQ(pacer.wait_for(10.0, true), 0.0);
  // 60s pause should be clamped to max_gap_s = 0.5s
  EXPECT_DOUBLE_EQ(pacer.wait_for(70.0, true), 0.0);
  EXPECT_EQ(fake_now, ms_point(1500));
  EXPECT_EQ(pacer.stats().gap_clamps, 1u);

  // Backward timestamp jump should re-anchor without sleeping
  EXPECT_DOUBLE_EQ(pacer.wait_for(5.0, true), 0.0);
  EXPECT_EQ(fake_now, ms_point(1500));
  EXPECT_EQ(pacer.stats().gap_clamps, 2u);
}

TEST(ReplayPacerTest, RealClockSmokeTest)
{
  ReplayPacerConfig cfg;
  cfg.rate = 1.0;
  ReplayPacer pacer(cfg);

  const auto t0 = Clock::now();
  for (int i = 0; i < 4; ++i) {
    (void)pacer.wait_for(static_cast<double>(i) * 0.015, true);
  }
  const double elapsed_ms =
    std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  EXPECT_GE(elapsed_ms, 35.0);
  EXPECT_EQ(pacer.stats().paced_scans, 4u);
}

}  // namespace
