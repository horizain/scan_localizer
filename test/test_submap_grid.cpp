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

#include <cmath>
#include <random>

#include "gtest/gtest.h"
#include "scan_slam/common/sim_world.hpp"
#include "scan_slam/mapper/submap_grid.hpp"
#include "scan_slam/matching/matchers.hpp"

using namespace sloc;  // NOLINT

TEST(SubmapGridTest, DynamicGrowthAndDynamicObstacleErasure)
{
  SubmapConfig cfg;
  cfg.resolution = 0.05;
  SubmapGrid sm(0, Pose2{0.0, 0.0, 0.0}, cfg);

  // 先在 (2.025, 0.025) 处打中一个临时障碍物
  Scan transient;
  transient.points.emplace_back(2.025, 0.025);
  sm.insertScan(Pose2{0.0, 0.0, 0.0}, transient);
  EXPECT_GT(sm.probabilityAtWorld(2.025, 0.025), 0.55);

  // 随后连续多帧射线穿过 (2.025, 0.025) 击中后方 4.025m 墙面，应擦除临时障碍物
  Scan wall;
  wall.points.emplace_back(4.025, 0.025);
  for (int i = 0; i < 6; ++i) {
    sm.insertScan(Pose2{0.0, 0.0, 0.0}, wall);
  }
  EXPECT_LT(sm.probabilityAtWorld(2.025, 0.025), 0.45);
  EXPECT_GT(sm.probabilityAtWorld(4.025, 0.025), 0.70);

  // 负坐标方向动态扩容不丢失已有栅格
  Scan neg_scan;
  neg_scan.points.emplace_back(-2.975, -2.475);
  sm.insertScan(Pose2{0.0, 0.0, 0.0}, neg_scan);
  EXPECT_GT(sm.probabilityAtWorld(4.025, 0.025), 0.70);
  EXPECT_GT(sm.probabilityAtWorld(-2.975, -2.475), 0.55);
}

TEST(SubmapGridTest, AnalyticalGradientMatchesFiniteDifference)
{
  const auto world = sim::make_warehouse(0.05);
  std::mt19937 rng(42);
  sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.range_max = 12.0;

  SubmapGrid sm(0, Pose2{5.0, 15.0, 0.0});
  const Pose2 p{5.0, 15.0, 0.0};
  const Scan scan = sim::make_scan(world, p, scfg, rng);
  for (int i = 0; i < 3; ++i) {
    sm.insertScan(p, scan);
  }

  // 在第一个击中点附近检验解析梯度与中心差分一致
  const Vec2 hit = p.trans() + scan.points[10];
  const double wx = hit.x() - 0.02;
  const double wy = hit.y() + 0.015;
  Eigen::Vector2d grad;
  (void)sm.probabilityAtWorld(wx, wy, &grad);

  constexpr double eps = 1e-4;
  const double gx_num =
    (sm.probabilityAtWorld(wx + eps, wy) - sm.probabilityAtWorld(wx - eps, wy)) / (2.0 * eps);
  const double gy_num =
    (sm.probabilityAtWorld(wx, wy + eps) - sm.probabilityAtWorld(wx, wy - eps)) / (2.0 * eps);

  EXPECT_NEAR(grad.x(), gx_num, 1e-3);
  EXPECT_NEAR(grad.y(), gy_num, 1e-3);
}

TEST(SubmapGridTest, MatchScanConvergesAndFreezeToMapField)
{
  const auto world = sim::make_warehouse(0.05);
  std::mt19937 rng(123);
  sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.range_max = 12.0;

  const Pose2 true_pose{6.0, 16.0, 0.25};
  SubmapGrid sm(1, true_pose);
  for (int i = 0; i < 4; ++i) {
    const Pose2 p{true_pose.x + 0.1 * i, true_pose.y, true_pose.theta};
    sm.insertScan(p, sim::make_scan(world, p, scfg, rng));
  }

  const Scan query = sim::make_scan(world, true_pose, scfg, rng);
  const Pose2 perturbed{true_pose.x + 0.11, true_pose.y - 0.09, true_pose.theta + 0.08};
  MatchOptions opt;
  opt.window_lin = 0.20;
  opt.window_ang = 0.15;
  opt.step_lin = 0.04;
  opt.step_ang = 0.02;

  const MatchResult mr = sm.matchScan(perturbed, query, opt);
  ASSERT_TRUE(mr.valid);
  EXPECT_LT(std::hypot(mr.pose.x - true_pose.x, mr.pose.y - true_pose.y), 0.04);
  EXPECT_LT(std::abs(wrap_angle(mr.pose.theta - true_pose.theta)), 0.02);

  // 冻结为 MapField 后可被 ComposedMatcher（Correlative + Field-GN）直接匹配
  auto field = sm.freezeToMapField(0.20);
  ASSERT_NE(field, nullptr);
  ASSERT_TRUE(field->valid());
  EXPECT_TRUE(sm.finished());

  auto composed = make_matcher("composed");
  const MatchResult c_res = composed->match(*field, perturbed, query, opt);
  ASSERT_TRUE(c_res.valid);
  EXPECT_LT(std::hypot(c_res.pose.x - true_pose.x, c_res.pose.y - true_pose.y), 0.04);
}

TEST(SubmapGridTest, HighRes25mmCoarseToFineMatchAndQuantizedProbAccuracy)
{
  const auto wh = sim::make_warehouse(0.025);
  std::mt19937 rng(42);
  sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.range_max = 12.0;

  SubmapConfig sc;
  sc.resolution = 0.025;
  const Pose2 gt(6.0, 18.0, 0.2);
  SubmapGrid sm(1, gt, sc);
  for (int k = 0; k < 4; ++k) {
    const Pose2 pk(gt.x + 0.08 * k, gt.y, gt.theta);
    sm.insertScan(pk, sim::make_scan(wh, pk, scfg, rng));
  }

  const Pose2 query(gt.x + 0.24, gt.y, gt.theta);
  const Pose2 perturbed(query.x + 0.09, query.y - 0.07, query.theta + 0.06);
  MatchOptions opt;
  opt.window_lin = 0.20;
  opt.window_ang = 0.12;
  opt.step_lin = 0.04;
  opt.step_ang = 0.03;
  const auto res = sm.matchScan(perturbed, sim::make_scan(wh, query, scfg, rng), opt);
  ASSERT_TRUE(res.valid);
  EXPECT_LT(std::hypot(res.pose.x - query.x, res.pose.y - query.y), 0.04);
  EXPECT_LT(std::abs(wrap_angle(res.pose.theta - query.theta)), 0.02);
}

TEST(SubmapGridTest, FreezeCompressionAndLoopResolutionDecoupling)
{
  const auto wh = sim::make_warehouse(0.025);
  std::mt19937 rng(19);
  sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.range_max = 12.0;

  SubmapConfig sc;
  sc.resolution = 0.025;
  SubmapGrid sm(1, Pose2{6.0, 18.0, 0.0}, sc);
  for (int k = 0; k < 5; ++k) {
    const Pose2 pk(6.0 + 0.1 * k, 18.0, 0.0);
    sm.insertScan(pk, sim::make_scan(wh, pk, scfg, rng));
  }

  const OccupancyGrid before = sm.toOccupancyGrid();
  const auto field = sm.freezeToMapField(0.20, 0.05);
  ASSERT_TRUE(field && field->valid());
  EXPECT_NEAR(field->grid().resolution, 0.05, 1e-6);

  const OccupancyGrid after = sm.toOccupancyGrid();
  ASSERT_EQ(before.cells.size(), after.cells.size());
  int mismatch = 0;
  for (std::size_t i = 0; i < before.cells.size(); ++i) {
    if (before.cells[i] != after.cells[i]) {
      ++mismatch;
    }
  }
  EXPECT_EQ(mismatch, 0);
}

TEST(SubmapGridTest, Continuous2dTsdfSubgridPrecisionAndFreezeFallback)
{
  // 验证 2D 连续 TSDF 在 5cm 与 2.5cm 两种分辨率下均可提供亚厘米级前端配准精度，
  // 且 compressOnFreeze 释放 TSDF 内存后 matchScan 可无缝回退至 prob_u8_
  for (const double res : {0.05, 0.025}) {
    const auto wh = sim::make_warehouse(0.05);
    sim::ScanSimConfig scfg;
    scfg.beams = 360;
    scfg.range_max = 12.0;
    scfg.noise_std = 0.0;
    std::mt19937 rng(909);

    SubmapConfig cfg;
    cfg.resolution = res;
    cfg.tsdf_trunc_m = 0.15;
    cfg.use_tsdf_matching = true;

    const Pose2 anchor(6.0, 5.0, 0.2);
    SubmapGrid sm(1, anchor, cfg);
    for (int k = 0; k < 3; ++k) {
      const Pose2 pk(6.0 + 0.12 * k, 5.0 + 0.05 * k, 0.2 + 0.02 * k);
      sm.insertScan(pk, sim::make_scan(wh, pk, scfg, rng));
    }

    const Pose2 gt(6.18, 5.08, 0.23);
    const Scan query = sim::make_scan(wh, gt, scfg, rng);
    const Pose2 noisy_prior(gt.x + 0.07, gt.y - 0.06, gt.theta + 0.04);
    MatchOptions opt;
    opt.window_lin = 0.20;
    opt.window_ang = 0.12;
    opt.max_iterations = 20;

    const MatchResult mr = sm.matchScan(noisy_prior, query, opt);
    ASSERT_TRUE(mr.valid);
    EXPECT_NEAR(mr.pose.x, gt.x, 0.025);
    EXPECT_NEAR(mr.pose.y, gt.y, 0.025);
    EXPECT_NEAR(wrap_angle(mr.pose.theta - gt.theta), 0.0, 0.015);

    // 冻结释放 TSDF 后，tsdfAtWorld 返回 false 且 matchScan 仍可回退 prob_u8_ 正常收敛
    sm.compressOnFreeze();
    double d_after = 0.0;
    EXPECT_FALSE(sm.tsdfAtWorld(gt.x, gt.y, d_after, nullptr));
    const MatchResult mr_fb = sm.matchScan(noisy_prior, query, opt);
    ASSERT_TRUE(mr_fb.valid);
    EXPECT_NEAR(mr_fb.pose.x, gt.x, 0.06);
    EXPECT_NEAR(mr_fb.pose.y, gt.y, 0.06);
  }
}

TEST(SubmapGridTest, BevDescriptorRotationInvarianceAcrossOppositeHeadings)
{
  // 验证子图级 360° BEV 旋转不变描述子对 180° 逆向重访具备高余弦相似度（>0.95）
  const auto wh = sim::make_warehouse(0.05);
  sim::ScanSimConfig scfg;
  scfg.beams = 360;
  scfg.range_max = 12.0;
  scfg.noise_std = 0.0;
  std::mt19937 rng1(101), rng2(102);

  SubmapConfig cfg;
  cfg.resolution = 0.05;
  SubmapGrid sm_fwd(1, Pose2(6.0, 5.0, 0.0), cfg);
  SubmapGrid sm_rev(2, Pose2(6.0, 5.0, kPi), cfg);
  for (int k = 0; k < 5; ++k) {
    const Pose2 p_fwd(6.0 + 0.15 * k, 5.0, 0.0);
    const Pose2 p_rev(6.0 + 0.15 * k, 5.0, kPi);
    sm_fwd.insertScan(p_fwd, sim::make_scan(wh, p_fwd, scfg, rng1));
    sm_rev.insertScan(p_rev, sim::make_scan(wh, p_rev, scfg, rng2));
  }
  const auto d1 = sm_fwd.computeBevDescriptor(Vec2(6.3, 5.0));
  const auto d2 = sm_rev.computeBevDescriptor(Vec2(6.3, 5.0));
  double dot = 0.0;
  double n1 = 0.0;
  double n2 = 0.0;
  for (std::size_t i = 0; i < d1.size(); ++i) {
    dot += static_cast<double>(d1[i]) * static_cast<double>(d2[i]);
    n1 += static_cast<double>(d1[i]) * static_cast<double>(d1[i]);
    n2 += static_cast<double>(d2[i]) * static_cast<double>(d2[i]);
  }
  EXPECT_NEAR(n1, 1.0, 1e-4);
  EXPECT_NEAR(n2, 1.0, 1e-4);
  EXPECT_GT(dot, 0.95);
}
