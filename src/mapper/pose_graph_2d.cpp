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

namespace
{

// PCM（成对一致性最大化）离群闭环边预筛选：
// 沿里程计链检查闭环对 (e_a, e_b) 构成的 4 边环路闭合误差 z_a * D_v * z_b^-1 * D_u^-1。
// - 互为一致的真闭环会形成高连通团（neighbors >= 2），放宽其 Cauchy 尺度充分拉回大环路；
// - 局部邻域内存在其他闭环却与所有邻近闭环冲突的孤立误闭环直接剔除（权重置 0）。
void computePcmLoopWeights(
  std::size_t num_nodes,
  const std::vector<PoseEdge2D> & edges,
  std::vector<double> & loop_delta_scale)
{
  loop_delta_scale.assign(edges.size(), 1.0);
  std::vector<std::size_t> loop_indices;
  for (std::size_t i = 0; i < edges.size(); ++i) {
    if (edges[i].is_loop_closure) {
      loop_indices.push_back(i);
    }
  }
  const std::size_t L = loop_indices.size();
  if (L < 3u || num_nodes < 2u) {
    return;
  }

  // 1. 沿顺序里程计边积分得到无闭环里程计链位姿与累计里程
  std::vector<Pose2> odom_pose(num_nodes);
  std::vector<double> odom_dist(num_nodes, 0.0);
  std::vector<bool> has_step(num_nodes, false);
  std::vector<Pose2> step_meas(num_nodes);
  for (const auto & e : edges) {
    if (!e.is_loop_closure && e.to_id == e.from_id + 1 &&
      e.information(0, 0) > 0.0 &&
      e.from_id >= 0 && static_cast<std::size_t>(e.to_id) < num_nodes)
    {
      has_step[static_cast<std::size_t>(e.to_id)] = true;
      step_meas[static_cast<std::size_t>(e.to_id)] = e.measurement;
    }
  }
  for (std::size_t i = 1; i < num_nodes; ++i) {
    if (has_step[i]) {
      odom_pose[i] = odom_pose[i - 1u] * step_meas[i];
      odom_dist[i] = odom_dist[i - 1u] +
        std::hypot(step_meas[i].x, step_meas[i].y);
    } else {
      odom_pose[i] = odom_pose[i - 1u];
      odom_dist[i] = odom_dist[i - 1u];
    }
  }

  // 2. 计算邻近闭环对的环路成对一致性
  std::vector<int> consistent_cnt(L, 0);
  std::vector<int> nearby_cnt(L, 0);
  for (std::size_t a = 0; a < L; ++a) {
    const auto & ea = edges[loop_indices[a]];
    const auto u1 = static_cast<std::size_t>(ea.from_id);
    const auto v1 = static_cast<std::size_t>(ea.to_id);
    for (std::size_t b = a + 1u; b < L; ++b) {
      const auto & eb = edges[loop_indices[b]];
      const auto u2 = static_cast<std::size_t>(eb.from_id);
      const auto v2 = static_cast<std::size_t>(eb.to_id);
      const double seg_u = std::abs(odom_dist[u2] - odom_dist[u1]);
      const double seg_v = std::abs(odom_dist[v2] - odom_dist[v1]);
      const double seg_len = seg_u + seg_v;
      if (seg_len > 35.0) {
        continue;
      }
      if (seg_len <= 18.0) {
        ++nearby_cnt[a];
        ++nearby_cnt[b];
      }
      const Pose2 d_u = odom_pose[u1].inverse() * odom_pose[u2];
      const Pose2 d_v = odom_pose[v1].inverse() * odom_pose[v2];
      const Pose2 cyc = ea.measurement * d_v * eb.measurement.inverse() * d_u.inverse();
      const double t_err = std::hypot(cyc.x, cyc.y);
      const double r_err = std::abs(wrap_angle(cyc.theta));
      const double t_lim = std::max(0.35, 0.06 * seg_len);
      const double r_lim = std::max(0.12, 0.015 * seg_len);
      if (t_err <= t_lim && r_err <= r_lim) {
        ++consistent_cnt[a];
        ++consistent_cnt[b];
      }
    }
  }

  for (std::size_t a = 0; a < L; ++a) {
    const std::size_t ei = loop_indices[a];
    if (nearby_cnt[a] >= 2 && consistent_cnt[a] == 0) {
      // 邻近有 >=2 条闭环但与全部邻近闭环均不一致 -> 判定为离群误闭环并剔除
      loop_delta_scale[ei] = 0.0;
    }
  }
}

}  // namespace

PoseGraphStats PoseGraph2D::optimize(const PoseGraphOptions & opt)
{
  PoseGraphStats stats;
  if (nodes_.size() < 2 || edges_.empty()) {
    stats.converged = true;
    return stats;
  }
  if (numLoopEdges() == 0u) {
    const double init_c = evaluateCost(opt.cauchy_delta);
    if (init_c < 1e-12) {
      stats.initial_cost = init_c;
      stats.final_cost = init_c;
      stats.converged = true;
      return stats;
    }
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
  std::vector<double> loop_delta_scale;
  computePcmLoopWeights(nodes_.size(), edges_, loop_delta_scale);

  // 对经多帧一致性确认且初值残差较大的大环路闭环，GNC 第一阶段按初始残差放宽 Cauchy 尺度，
  // 使其在数米级大环路处仍能提供足够梯度拉回位姿，随后第二阶段切回标准 cauchy_delta 精细收敛。
  std::vector<double> stage1_scale = loop_delta_scale;
  bool has_large_confirmed_loop = false;
  for (std::size_t ei = 0; ei < edges_.size(); ++ei) {
    const auto & edge = edges_[ei];
    if (!edge.is_loop_closure || !edge.multi_frame_confirmed || loop_delta_scale[ei] <= 0.0) {
      continue;
    }
    const Eigen::Vector3d e = edgeError(
      nodes_[static_cast<std::size_t>(edge.from_id)].pose,
      nodes_[static_cast<std::size_t>(edge.to_id)].pose,
      edge.measurement);
    const double e_omega_e = std::max(0.0, e.dot(edge.information * e));
    const double maha = std::sqrt(e_omega_e);
    if (maha > 5.0 * std::max(0.1, opt.cauchy_delta)) {
      stage1_scale[ei] = std::max(
        loop_delta_scale[ei],
        2.0 * maha / std::max(0.1, opt.cauchy_delta));
      has_large_confirmed_loop = true;
    }
  }

  using Triplet = Eigen::Triplet<double>;
  std::vector<Triplet> triplets;
  triplets.reserve(edges_.size() * 36 + static_cast<std::size_t>(dim));
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
  bool pattern_analyzed = false;

  auto run_lm_stage = [&](const std::vector<double> & scales, int max_iters, bool record_init) {
      auto eval_weighted_cost = [&]() {
          double total = 0.0;
          for (std::size_t ei = 0; ei < edges_.size(); ++ei) {
            const auto & edge = edges_[ei];
            const double sc = scales[ei];
            if (edge.is_loop_closure && sc <= 0.0) {
              continue;
            }
            const Eigen::Vector3d e = edgeError(
              nodes_[static_cast<std::size_t>(edge.from_id)].pose,
              nodes_[static_cast<std::size_t>(edge.to_id)].pose,
              edge.measurement);
            const double e_omega_e = std::max(0.0, e.dot(edge.information * e));
            total += robustCost(e_omega_e, edge.is_loop_closure, opt.cauchy_delta * sc);
          }
          return total;
        };

      double cur_cost = eval_weighted_cost();
      if (record_init) {
        stats.initial_cost = cur_cost;
      }
      stats.final_cost = cur_cost;
      double lambda = std::max(1e-8, opt.lm_init_lambda);

      for (int iter = 0; iter < max_iters; ++iter) {
        triplets.clear();
        Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);
        Eigen::VectorXd diag_h = Eigen::VectorXd::Zero(dim);

        for (std::size_t ei = 0; ei < edges_.size(); ++ei) {
          const auto & edge = edges_[ei];
          const double sc = scales[ei];
          if (edge.is_loop_closure && sc <= 0.0) {
            continue;
          }
          const int id_i = edge.from_id;
          const int id_j = edge.to_id;
          const Pose2 & pi = nodes_[static_cast<std::size_t>(id_i)].pose;
          const Pose2 & pj = nodes_[static_cast<std::size_t>(id_j)].pose;

          const Eigen::Vector3d e = edgeError(pi, pj, edge.measurement);
          const double e_omega_e = std::max(0.0, e.dot(edge.information * e));
          const double w = robustWeight(e_omega_e, edge.is_loop_closure, opt.cauchy_delta * sc);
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

        const double cand_cost = eval_weighted_cost();
        ++stats.iterations;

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
          for (std::size_t i = 0; i < nodes_.size(); ++i) {
            nodes_[i].pose = backup[i];
          }
          lambda = std::min(opt.lm_max_lambda, lambda * 5.0);
          if (lambda >= opt.lm_max_lambda) {
            break;
          }
        }
      }
    };

  if (has_large_confirmed_loop) {
    const int stage1_iters = std::max(8, opt.max_iterations / 2);
    run_lm_stage(stage1_scale, stage1_iters, true);
    stats.converged = false;
    run_lm_stage(loop_delta_scale, opt.max_iterations, false);
  } else {
    run_lm_stage(loop_delta_scale, opt.max_iterations, true);
  }



  return stats;
}

PoseGraphStats PoseGraph2D::optimizeLocalSpan(
  int min_node_id, int max_node_id, const PoseGraphOptions & opt)
{
  PoseGraphStats stats;
  const int n_total = static_cast<int>(nodes_.size());
  if (n_total < 2 || edges_.empty()) {
    stats.converged = true;
    return stats;
  }
  const int lo = std::clamp(min_node_id, 0, n_total - 1);
  const int hi = std::clamp(max_node_id, lo, n_total - 1);
  if (lo == 0 && hi == n_total - 1) {
    return optimize(opt);
  }
  if (hi - lo < 1) {
    stats.converged = true;
    return stats;
  }

  // 构建局部子图：锚定 lo 节点，纳入两端均落在 [lo, hi] 内的全部约束边
  PoseGraph2D sub;
  for (int id = lo; id <= hi; ++id) {
    const bool fix = (id == lo) || nodes_[static_cast<std::size_t>(id)].fixed;
    sub.addNode(nodes_[static_cast<std::size_t>(id)].pose, fix);
  }
  for (const auto & e : edges_) {
    if (e.from_id >= lo && e.from_id <= hi && e.to_id >= lo && e.to_id <= hi) {
      PoseEdge2D se = e;
      se.from_id -= lo;
      se.to_id -= lo;
      sub.addEdge(se);
    }
  }
  stats = sub.optimize(opt);

  const Pose2 old_hi = nodes_[static_cast<std::size_t>(hi)].pose;
  for (int id = lo; id <= hi; ++id) {
    nodes_[static_cast<std::size_t>(id)].pose = sub.nodePose(id - lo);
  }
  const Pose2 new_hi = nodes_[static_cast<std::size_t>(hi)].pose;
  const Pose2 tail_corr = new_hi * old_hi.inverse();
  for (int id = hi + 1; id < n_total; ++id) {
    nodes_[static_cast<std::size_t>(id)].pose =
      tail_corr * nodes_[static_cast<std::size_t>(id)].pose;
  }
  return stats;
}

}  // namespace sloc
