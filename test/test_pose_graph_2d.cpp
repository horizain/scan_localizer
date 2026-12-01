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
#include <vector>

#include "gtest/gtest.h"
#include "scan_slam/mapper/pose_graph_2d.hpp"

using namespace sloc;  // NOLINT

TEST(PoseGraph2DTest, ClosedSquareLoopEliminatesDrift)
{
  // 构造 10m x 10m 闭环方框（40 步），里程计每步带明显旋转漂移
  std::vector<Pose2> gt;
  for (int i = 0; i < 10; ++i) {
    gt.emplace_back(i * 1.0, 0.0, 0.0);
  }
  for (int i = 0; i < 10; ++i) {
    gt.emplace_back(10.0, i * 1.0, kPi * 0.5);
  }
  for (int i = 0; i < 10; ++i) {
    gt.emplace_back(10.0 - i * 1.0, 10.0, kPi);
  }
  for (int i = 0; i < 10; ++i) {
    gt.emplace_back(0.0, 10.0 - i * 1.0, -kPi * 0.5);
  }

  PoseGraph2D graph;
  Pose2 drifted{0.0, 0.0, 0.0};
  graph.addNode(drifted, /*fixed=*/true);

  const Eigen::Matrix3d odom_info = Eigen::Vector3d(100.0, 100.0, 400.0).asDiagonal();
  for (std::size_t i = 1; i < gt.size(); ++i) {
    Pose2 rel = gt[i - 1].inverse() * gt[i];
    // 注入 2% 平移缩放误差与每步 +0.008 rad 航向漂移
    rel.x *= 1.02;
    rel.theta = wrap_angle(rel.theta + 0.008);
    drifted = drifted * rel;
    graph.addNode(drifted, false);
    graph.addEdge({static_cast<int>(i - 1), static_cast<int>(i), rel, odom_info, false});
  }

  // 优化前末节点漂移应大于 1.0m
  const Pose2 end_before = graph.nodePose(static_cast<int>(gt.size() - 1));
  const double err_before = std::hypot(
    end_before.x - gt.back().x, end_before.y - gt.back().y);
  EXPECT_GT(err_before, 1.0);

  // 加入从末节点回到 0 号节点的精确闭环约束
  const Pose2 loop_meas = gt.back().inverse() * gt.front();
  const Eigen::Matrix3d loop_info = Eigen::Vector3d(500.0, 500.0, 1000.0).asDiagonal();
  graph.addEdge({static_cast<int>(gt.size() - 1), 0, loop_meas, loop_info, true});

  PoseGraphOptions opt;
  opt.cauchy_delta = 20.0;  // 闭环初值误差较大时允许充分拉回
  const PoseGraphStats st = graph.optimize(opt);
  EXPECT_TRUE(st.converged);
  EXPECT_LT(st.final_cost, st.initial_cost * 0.1);

  const Pose2 end_after = graph.nodePose(static_cast<int>(gt.size() - 1));
  const double err_after = std::hypot(
    end_after.x - gt.back().x, end_after.y - gt.back().y);
  EXPECT_LT(err_after, 0.25);
}

TEST(PoseGraph2DTest, CauchyKernelSuppressesGrossOutlierLoop)
{
  auto build_graph = [](bool use_robust) {
      PoseGraph2D graph;
      const Eigen::Matrix3d info = Eigen::Vector3d(100.0, 100.0, 200.0).asDiagonal();
      for (int i = 0; i < 20; ++i) {
        graph.addNode(Pose2{static_cast<double>(i), 0.0, 0.0}, i == 0);
        if (i > 0) {
          graph.addEdge({i - 1, i, Pose2{1.0, 0.0, 0.0}, info, false});
        }
      }
      // 注入一条完全错误的 9.4m 假闭环边
      graph.addEdge({0, 19, Pose2{11.0, 5.0, 0.8}, info, use_robust});
      return graph;
    };

  PoseGraph2D g_robust = build_graph(true);
  PoseGraph2D g_plain = build_graph(false);

  PoseGraphOptions opt;
  opt.cauchy_delta = 1.0;
  (void)g_robust.optimize(opt);
  (void)g_plain.optimize(opt);

  const Pose2 p_robust = g_robust.nodePose(19);
  const Pose2 p_plain = g_plain.nodePose(19);
  const double err_robust = std::hypot(p_robust.x - 19.0, p_robust.y);
  const double err_plain = std::hypot(p_plain.x - 19.0, p_plain.y);

  // 无鲁棒核时全图被拉偏 >4m，启用 Cauchy 后误差压缩超过 85%
  EXPECT_GT(err_plain, 4.0);
  EXPECT_LT(err_robust, 0.75);
  EXPECT_LT(std::abs(wrap_angle(p_robust.theta)), 0.1);
}

TEST(PoseGraph2DTest, Large500NodeLoopClosureConvergesCleanly)
{
  PoseGraph2D g;
  constexpr int kN = 500;
  constexpr double kRadius = 40.0;
  std::vector<Pose2> gt;
  gt.reserve(kN);
  for (int i = 0; i < kN; ++i) {
    const double ang = kTwoPi * static_cast<double>(i) / static_cast<double>(kN);
    gt.emplace_back(kRadius * std::cos(ang), kRadius * std::sin(ang), wrap_angle(ang + 0.5 * kPi));
  }

  Pose2 odom = gt[0];
  g.addNode(odom, true);
  const Eigen::Matrix3d info_odom = Eigen::Vector3d(100.0, 100.0, 200.0).asDiagonal();
  for (int i = 1; i < kN; ++i) {
    Pose2 d = gt[i - 1].inverse() * gt[i];
    d.x *= 1.015;
    d.theta = wrap_angle(d.theta + 0.002);
    odom = odom * d;
    g.addNode(odom, false);
    g.addEdge({i - 1, i, d, info_odom, false});
  }
  const Pose2 loop_meas = gt[kN - 1].inverse() * gt[0];
  g.addEdge({kN - 1, 0, loop_meas, Eigen::Vector3d(200.0, 200.0, 400.0).asDiagonal(), true});

  PoseGraphOptions opt;
  opt.max_iterations = 50;
  const auto st = g.optimize(opt);
  EXPECT_TRUE(st.converged);
  EXPECT_LT(st.final_cost, st.initial_cost * 0.05);
  const Pose2 p_end = g.nodePose(kN - 1);
  EXPECT_LT(std::hypot(p_end.x - gt[kN - 1].x, p_end.y - gt[kN - 1].y), 0.35);
}
