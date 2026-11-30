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

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <random>
#include <thread>
#include <vector>

#include "scan_slam/core_api.hpp"
#include "scan_slam/sim_world.hpp"

namespace
{

namespace fs = std::filesystem;

TEST(LocalizerPipelineTest, EndToEndTrackingAndPosePersistence)
{
  const fs::path dir = fs::temp_directory_path() / "sloc_pipeline_test";
  std::error_code ec;
  fs::remove_all(dir, ec);
  const fs::path persist_file = dir / "anchor.json";

  const auto grid = sloc::sim::make_warehouse(0.05);
  sloc::PipelineConfig cfg;
  cfg.core.use_imu_yaw = true;
  cfg.global_async = false;
  cfg.pose_persist_path = persist_file.string();
  cfg.pose_persist_interval_s = 0.0;

  sloc::LocalizerPipeline pipe(cfg);
  ASSERT_TRUE(pipe.load_map(grid));
  ASSERT_TRUE(pipe.has_map());
  EXPECT_EQ(pipe.map_hash().size(), 16u);

  const sloc::Pose2 gt0(6.0, 5.0, 0.3);
  pipe.set_initial_pose(gt0);

  std::mt19937 rng(7);
  sloc::sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.noise_std = 0.005;

  for (int step = 0; step < 5; ++step) {
    const double t = 10.0 + 0.1 * static_cast<double>(step);
    const sloc::Pose2 gt(gt0.x + 0.10 * step, gt0.y, gt0.theta);
    pipe.push_odom(t, sloc::Pose2(0.10 * step, 0.0, 0.0), 1.0, 0.0, 0.0);
    EXPECT_TRUE(pipe.push_imu_gyro(t, 0.0));
    const auto scan = sloc::sim::make_scan(grid, gt, scfg, rng);
    const auto out = pipe.process_scan(t, scan);
    EXPECT_EQ(out.state, sloc::LocState::TRACKING);
    EXPECT_TRUE(out.accepted);
    EXPECT_LT(std::hypot(out.pose.x - gt.x, out.pose.y - gt.y), 0.10);
  }

  sloc::PersistedPose loaded;
  EXPECT_TRUE(sloc::load_persisted_pose(persist_file.string(), pipe.map_hash(), loaded));
  fs::remove_all(dir, ec);
}

TEST(LocalizerPipelineTest, FineModeHypothesesNomotionAndDiagnostics)
{
  const auto grid = sloc::sim::make_warehouse(0.05);
  sloc::PipelineConfig cfg;
  cfg.global_async = false;

  sloc::LocalizerPipeline pipe(cfg);
  ASSERT_TRUE(pipe.load_map(grid));
  EXPECT_FALSE(pipe.fine_mode());

  // 外部假设注入应在 UNINIT 下直接引导定位锁定
  const sloc::Pose2 gt(6.0, 5.0, 0.2);
  pipe.add_hypotheses({sloc::Pose2(6.08, 4.95, 0.25)});

  std::mt19937 rng(19);
  sloc::sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.noise_std = 0.005;
  const auto scan = sloc::sim::make_scan(grid, gt, scfg, rng);

  double scan_ms = -1.0;
  const auto out = pipe.process_scan_with_odom(
    1.0, scan, true, sloc::Pose2(0.0, 0.0, 0.0), false, &scan_ms);
  EXPECT_GE(scan_ms, 0.0);
  EXPECT_EQ(out.state, sloc::LocState::TRACKING);
  EXPECT_LT(std::hypot(out.pose.x - gt.x, out.pose.y - gt.y), 0.12);

  // 切换精修模式与匹配器，并触发静止更新
  pipe.set_fine_mode(true);
  EXPECT_TRUE(pipe.fine_mode());
  EXPECT_TRUE(pipe.set_matcher("field_gn"));
  EXPECT_FALSE(pipe.set_matcher("nonexistent_matcher"));

  sloc::CoreOutput nm_out;
  double nm_ms = -1.0;
  ASSERT_TRUE(pipe.nomotion_update(1.2, nm_out, &nm_ms));
  EXPECT_GE(nm_ms, 0.0);
  EXPECT_EQ(nm_out.state, sloc::LocState::TRACKING);

  const auto diag = pipe.diagnostics_snapshot(&nm_out);
  EXPECT_TRUE(diag.fine_on);
  EXPECT_TRUE(diag.last_map_load_ok);
  EXPECT_EQ(diag.map_hash.size(), 16u);
  EXPECT_FALSE(diag.hypotheses.empty());

  // 无效 IMU dt 应返回 false 并输出 dt
  EXPECT_TRUE(pipe.push_imu_gyro(2.0, 0.1, 0.5));
  double bad_dt = 0.0;
  EXPECT_FALSE(pipe.push_imu_gyro(3.0, 0.1, 0.5, &bad_dt));
  EXPECT_NEAR(bad_dt, 1.0, 1e-6);
}

TEST(LocalizerPipelineTest, ConcurrentOdomImuAndScanNoDataRace)
{
  const auto grid = sloc::sim::make_warehouse(0.05);
  sloc::PipelineConfig cfg;
  cfg.core.use_imu_yaw = true;
  cfg.global_async = false;

  sloc::LocalizerPipeline pipe(cfg);
  ASSERT_TRUE(pipe.load_map(grid));
  const sloc::Pose2 gt(6.0, 5.0, 0.1);
  pipe.set_initial_pose(gt);

  std::mt19937 rng(11);
  sloc::sim::ScanSimConfig scfg;
  scfg.beams = 180;
  const auto scan = sloc::sim::make_scan(grid, gt, scfg, rng);

  std::thread sensor_thr([&]() {
      for (int i = 0; i < 60; ++i) {
        const double t = 1.0 + 0.005 * static_cast<double>(i);
        pipe.push_odom(t, sloc::Pose2(0.0, 0.0, 0.0));
        pipe.push_imu_gyro(t, 0.0);
      }
    });
  for (int k = 0; k < 5; ++k) {
    const auto out = pipe.process_scan(1.05 + 0.05 * static_cast<double>(k), scan);
    EXPECT_EQ(out.state, sloc::LocState::TRACKING);
  }
  sensor_thr.join();
}

TEST(LocalizerPipelineTest, AsyncGlobalRecoversUnderTightInitialBudget)
{
  const auto grid = sloc::sim::make_warehouse(0.05);
  sloc::PipelineConfig cfg;
  cfg.global_async = true;
  cfg.global_worker.max_time_ms = 5.0;
  cfg.global_worker.n_hypotheses = 6;
  cfg.global_retry_cooldown_s = 0.05;

  sloc::LocalizerPipeline pipe(cfg);
  ASSERT_TRUE(pipe.load_map(grid));
  ASSERT_TRUE(pipe.request_global(true, 1.0));

  std::mt19937 rng(73);
  sloc::sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.noise_std = 0.01;
  const sloc::Pose2 gt(6.0, 5.0, 0.7);
  const auto scan = sloc::sim::make_scan(grid, gt, scfg, rng);

  bool recovered = false;
  sloc::CoreOutput last_out;
  for (int i = 0; i < 60; ++i) {
    const double t = 1.0 + 0.05 * static_cast<double>(i);
    pipe.push_odom(t, sloc::Pose2(0.0, 0.0, 0.0));
    last_out = pipe.process_scan(t, scan);
    if (last_out.state == sloc::LocState::TRACKING && last_out.accepted) {
      recovered = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_TRUE(recovered);
  EXPECT_LT(std::hypot(last_out.pose.x - gt.x, last_out.pose.y - gt.y), 0.35);
  EXPECT_LT(std::abs(sloc::wrap_angle(last_out.pose.theta - gt.theta)), 0.25);
  const auto diag = pipe.diagnostics_snapshot(&last_out);
  EXPECT_GT(diag.mapbuild_cpu_ms, 0.0);
  EXPECT_GT(diag.match_cpu_ms, 0.0);
  EXPECT_GT(diag.global_cpu_ms, 0.0);
}

}  // namespace
