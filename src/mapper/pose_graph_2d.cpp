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

#include "scan_slam/mapper/pose_graph_2d.hpp"

#include <algorithm>
#include <cmath>

#include "Eigen/SparseCholesky"
#include "Eigen/SparseCore"

namespace sloc
{

int PoseGraph2D::addNode(const Pose2 & pose, bool fixed)
{
  const int id = static_cast<int>(nodes_.size());
  nodes_.push_back({pose, fixed});
  return id;
}

void PoseGraph2D::addEdge(const PoseEdge2D & edge)
{
  if (edge.from_id < 0 || edge.to_id < 0 ||
    static_cast<std::size_t>(edge.from_id) >= nodes_.size() ||
    static_cast<std::size_t>(edge.to_id) >= nodes_.size() ||
    edge.from_id == edge.to_id)
  {
    return;
  }
  edges_.push_back(edge);
}

void PoseGraph2D::setNodePose(int node_id, const Pose2 & pose)
{
  if (node_id >= 0 && static_cast<std::size_t>(node_id) < nodes_.size()) {
    nodes_[static_cast<std::size_t>(node_id)].pose = pose;
  }
}

Pose2 PoseGraph2D::nodePose(int node_id) const
{
  if (node_id >= 0 && static_cast<std::size_t>(node_id) < nodes_.size()) {
    return nodes_[static_cast<std::size_t>(node_id)].pose;
  }
  return Pose2{};
}

bool PoseGraph2D::isNodeFixed(int node_id) const
{
  if (node_id >= 0 && static_cast<std::size_t>(node_id) < nodes_.size()) {
    return nodes_[static_cast<std::size_t>(node_id)].fixed;
  }
  return false;
}

std::size_t PoseGraph2D::numLoopEdges() const
{
  std::size_t count = 0;
  for (const auto & e : edges_) {
    if (e.is_loop_closure) {
      ++count;
    }
  }
  return count;
}

void PoseGraph2D::clear()
{
  nodes_.clear();
  edges_.clear();
}

Eigen::Vector3d PoseGraph2D::edgeError(
  const Pose2 & pi, const Pose2 & pj, const Pose2 & z_ij)
{
  const double c = std::cos(pi.theta);
  const double s = std::sin(pi.theta);
  const double dx = pj.x - pi.x;
  const double dy = pj.y - pi.y;

  // e = [R_i^T (t_j - t_i) - z_t; wrap(theta_j - theta_i - z_theta)]
  Eigen::Vector3d e;
  e(0) = c * dx + s * dy - z_ij.x;
  e(1) = -s * dx + c * dy - z_ij.y;
  e(2) = wrap_angle(pj.theta - pi.theta - z_ij.theta);
  return e;
}

double PoseGraph2D::robustCost(double e_omega_e, bool use_cauchy, double delta)
{
  if (!use_cauchy) {
    return 0.5 * e_omega_e;
  }
  const double d2 = std::max(1e-6, delta * delta);
  return 0.5 * d2 * std::log(1.0 + e_omega_e / d2);
}

double PoseGraph2D::robustWeight(double e_omega_e, bool use_cauchy, double delta)
{
  if (!use_cauchy) {
    return 1.0;
  }
  const double d2 = std::max(1e-6, delta * delta);
  return 1.0 / (1.0 + e_omega_e / d2);
}

double PoseGraph2D::evaluateCost(double cauchy_delta) const
{
  double total = 0.0;
  for (const auto & edge : edges_) {
    const Eigen::Vector3d e = edgeError(
      nodes_[static_cast<std::size_t>(edge.from_id)].pose,
      nodes_[static_cast<std::size_t>(edge.to_id)].pose,
      edge.measurement);
    const double e_omega_e = std::max(0.0, e.dot(edge.information * e));
    total += robustCost(e_omega_e, edge.is_loop_closure, cauchy_delta);
  }
  return total;
}

PoseGraphStats PoseGraph2D::optimize(const PoseGraphOptions & opt)
{
  PoseGraphStats stats;
  if (nodes_.size() < 2 || edges_.empty()) {
    stats.converged = true;
    return stats;
  }

  // 将所有未固定节点映射到紧凑的自由变量索引 [0, num_free)
  std::vector<int> free_idx(nodes_.size(), -1);
  int num_free = 0;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (!nodes_[i].fixed) {
      free_idx[i] = num_free++;
    }
  }
  // 若所有节点均未固定，默认锚定 0 号节点防止全局零空间漂移
  if (num_free == static_cast<int>(nodes_.size())) {
    free_idx[0] = -1;
    num_free = 0;
    for (std::size_t i = 1; i < nodes_.size(); ++i) {
      free_idx[i] = num_free++;
    }
  }
  if (num_free == 0) {
    stats.converged = true;
    return stats;
  }

  const int dim = 3 * num_free;
  double cur_cost = evaluateCost(opt.cauchy_delta);
  stats.initial_cost = cur_cost;
  stats.final_cost = cur_cost;

  double lambda = std::max(1e-8, opt.lm_init_lambda);
  using Triplet = Eigen::Triplet<double>;
  std::vector<Triplet> triplets;
  triplets.reserve(edges_.size() * 36 + static_cast<std::size_t>(dim));

  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
  bool pattern_analyzed = false;

  for (int iter = 0; iter < opt.max_iterations; ++iter) {
    triplets.clear();
    Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);
    Eigen::VectorXd diag_h = Eigen::VectorXd::Zero(dim);

    for (const auto & edge : edges_) {
      const int id_i = edge.from_id;
      const int id_j = edge.to_id;
      const Pose2 & pi = nodes_[static_cast<std::size_t>(id_i)].pose;
      const Pose2 & pj = nodes_[static_cast<std::size_t>(id_j)].pose;

      const Eigen::Vector3d e = edgeError(pi, pj, edge.measurement);
      const double e_omega_e = std::max(0.0, e.dot(edge.information * e));
      const double w = robustWeight(e_omega_e, edge.is_loop_closure, opt.cauchy_delta);
      const Eigen::Matrix3d Omega = w * edge.information;

      const double c = std::cos(pi.theta);
      const double s = std::sin(pi.theta);
      const double dx = pj.x - pi.x;
      const double dy = pj.y - pi.y;

      Eigen::Matrix3d Ji;
      Ji << -c, -s, -s * dx + c * dy,
        s, -c, -c * dx - s * dy,
        0.0, 0.0, -1.0;

      Eigen::Matrix3d Jj;
      Jj << c, s, 0.0,
        -s, c, 0.0,
        0.0, 0.0, 1.0;

      const int fi = free_idx[static_cast<std::size_t>(id_i)];
      const int fj = free_idx[static_cast<std::size_t>(id_j)];

      auto add_block = [&](int row_blk, int col_blk, const Eigen::Matrix3d & M) {
          const int r0 = 3 * row_blk;
          const int c0 = 3 * col_blk;
          for (int r = 0; r < 3; ++r) {
            for (int col = 0; col < 3; ++col) {
              triplets.emplace_back(r0 + r, c0 + col, M(r, col));
            }
          }
        };

      if (fi >= 0) {
        const Eigen::Matrix3d Hii = Ji.transpose() * Omega * Ji;
        add_block(fi, fi, Hii);
        b.segment<3>(3 * fi).noalias() += Ji.transpose() * Omega * e;
        diag_h.segment<3>(3 * fi) += Hii.diagonal();
      }
      if (fj >= 0) {
        const Eigen::Matrix3d Hjj = Jj.transpose() * Omega * Jj;
        add_block(fj, fj, Hjj);
        b.segment<3>(3 * fj).noalias() += Jj.transpose() * Omega * e;
        diag_h.segment<3>(3 * fj) += Hjj.diagonal();
      }
      if (fi >= 0 && fj >= 0) {
        const Eigen::Matrix3d Hij = Ji.transpose() * Omega * Jj;
        add_block(fi, fj, Hij);
        add_block(fj, fi, Hij.transpose());
      }
    }

    // LM 阻尼对角项
    for (int k = 0; k < dim; ++k) {
      const double damp = lambda * std::max(1.0, diag_h(k));
      triplets.emplace_back(k, k, damp);
    }

    Eigen::SparseMatrix<double> H(dim, dim);
    H.setFromTriplets(triplets.begin(), triplets.end());

    if (!pattern_analyzed) {
      solver.analyzePattern(H);
      pattern_analyzed = true;
    }
    solver.factorize(H);
    if (solver.info() != Eigen::Success) {
      lambda = std::min(opt.lm_max_lambda, lambda * 10.0);
      continue;
    }

    const Eigen::VectorXd delta = solver.solve(-b);
    if (solver.info() != Eigen::Success || !delta.allFinite()) {
      lambda = std::min(opt.lm_max_lambda, lambda * 10.0);
      continue;
    }

    // 备份并试探更新
    std::vector<Pose2> backup(nodes_.size());
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      backup[i] = nodes_[i].pose;
      const int fi = free_idx[i];
      if (fi >= 0) {
        nodes_[i].pose.x += delta(3 * fi);
        nodes_[i].pose.y += delta(3 * fi + 1);
        nodes_[i].pose.theta = wrap_angle(nodes_[i].pose.theta + delta(3 * fi + 2));
      }
    }

    const double cand_cost = evaluateCost(opt.cauchy_delta);
    stats.iterations = iter + 1;

    if (cand_cost <= cur_cost + 1e-12) {
      const double rel_drop =
        (cur_cost - cand_cost) / std::max(1.0, cur_cost);
      cur_cost = cand_cost;
      stats.final_cost = cur_cost;
      lambda = std::max(1e-7, lambda * 0.35);

      if (delta.norm() < opt.step_norm_tol || rel_drop < opt.rel_cost_tol) {
        stats.converged = true;
        break;
      }
    } else {
      // 回滚并增大阻尼
      for (std::size_t i = 0; i < nodes_.size(); ++i) {
        nodes_[i].pose = backup[i];
      }
      lambda = std::min(opt.lm_max_lambda, lambda * 5.0);
      if (lambda >= opt.lm_max_lambda) {
        break;
      }
    }
  }

  return stats;
}

}  // namespace sloc
