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
// ============================================================================
// PoseGraph2D —— 零外部依赖 2D SE(2) 稀疏位姿图优化器（纯 C++20 + Eigen Sparse）
//
// 特性：
//   · 状态变量为关键帧 SE(2) 位姿 [x, y, θ]；
//   · 解析雅可比 + Eigen::SimplicialLDLT 稀疏 Levenberg-Marquardt 求解；
//   · 闭环边自动挂接 Cauchy IRLS 鲁棒核，抑制偶发假闭环拉崩全图；
//   · 直接接收各向异性 3x3 信息矩阵（如来自 FieldGnMatcher 未阻尼 Hessian）。
// ============================================================================
#include <cstddef>
#include <vector>

#include "Eigen/Dense"
#include "scan_slam/common/se2.hpp"

namespace sloc
{

struct PoseEdge2D
{
  int from_id{0};
  int to_id{0};
  Pose2 measurement{};                             // 观测相对位姿 T_from^-1 * T_to
  Eigen::Matrix3d information{Eigen::Matrix3d::Identity()};  // 3x3 信息矩阵 Ω = Σ^-1
  bool is_loop_closure{false};                     // true 时启用 Cauchy 鲁棒核
  bool multi_frame_confirmed{false};               // true 时表示经多帧一致性检验确认的大环路闭环
};

struct PoseGraphOptions
{
  int max_iterations{60};
  double cauchy_delta{1.0};       // Cauchy 鲁棒核尺度（以马氏残差 ||e||_Ω 计）
  double lm_init_lambda{1e-3};
  double lm_max_lambda{1e6};
  double rel_cost_tol{1e-6};
  double step_norm_tol{1e-6};
};

struct PoseGraphStats
{
  int iterations{0};
  double initial_cost{0.0};
  double final_cost{0.0};
  bool converged{false};
};

class PoseGraph2D
{
public:
  int addNode(const Pose2 & pose, bool fixed = false);
  void addEdge(const PoseEdge2D & edge);

  void setNodePose(int node_id, const Pose2 & pose);
  Pose2 nodePose(int node_id) const;
  bool isNodeFixed(int node_id) const;

  std::size_t numNodes() const {return nodes_.size();}
  std::size_t numEdges() const {return edges_.size();}
  const std::vector<PoseEdge2D> & edges() const {return edges_;}
  std::size_t numLoopEdges() const;

  // 计算当前所有边的总鲁棒代价
  double evaluateCost(double cauchy_delta = 1.0) const;

  // 执行稀疏 Levenberg-Marquardt 优化
  PoseGraphStats optimize(const PoseGraphOptions & opt = {});

  // 局部活跃窗口增量优化：仅求解 [min_node_id, max_node_id] 活跃子图并刚性外推尾部节点，
  // 面向 5,000+ 节点超大图将单次局部闭环优化耗时压至常数级
  PoseGraphStats optimizeLocalSpan(
    int min_node_id, int max_node_id, const PoseGraphOptions & opt = {});

  void clear();

private:
  struct Node
  {
    Pose2 pose;
    bool fixed{false};
  };

  static Eigen::Vector3d edgeError(
    const Pose2 & pi, const Pose2 & pj, const Pose2 & z_ij);
  static double robustCost(double e_omega_e, bool use_cauchy, double delta);
  static double robustWeight(double e_omega_e, bool use_cauchy, double delta);

  std::vector<Node> nodes_;
  std::vector<PoseEdge2D> edges_;
};

}  // namespace sloc
