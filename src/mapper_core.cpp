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

#include "scan_slam/mapper_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <utility>

#include "scan_slam/thread_utils.hpp"

namespace sloc
{

MapperCore::MapperCore(const MapperConfig & cfg)
: cfg_(cfg)
{
  cfg_.submap_num_scans = std::max(6, cfg_.submap_num_scans);
  cfg_.scan_subsample = std::max(1, cfg_.scan_subsample);
  cfg_.imu_bias_alpha = std::clamp(cfg_.imu_bias_alpha, 0.001, 0.5);
  cfg_.max_gyro_bias = std::max(0.05, cfg_.max_gyro_bias);
  loop_fine_matcher_ = std::make_shared<FieldGnMatcher>();
  loop_matcher_ = std::make_shared<ComposedMatcher>(
    std::make_shared<CorrelativeMatcher>(),
    loop_fine_matcher_);
  spatial_cell_size_m_ = std::max(4.0, cfg_.loop_search_radius_m);
  P4_ = Eigen::Matrix4d::Zero();
  P4_(0, 0) = 1e-4;
  P4_(1, 1) = 1e-4;
  P4_(2, 2) = 1e-4;
  P4_(3, 3) = std::max(1e-6, cfg_.gyro_bias_init_var);
}

void MapperCore::resetPoseCovarianceKeepBias()
{
  const double bg_var = std::max(1e-9, P4_(3, 3));
  P4_ = Eigen::Matrix4d::Zero();
  P4_(0, 0) = 1e-4;
  P4_(1, 1) = 1e-4;
  P4_(2, 2) = 1e-4;
  P4_(3, 3) = bg_var;
}

void MapperCore::reset()
{
  current_pose_ = Pose2{};
  last_kf_pose_ = Pose2{};
  last_odom_pose_ = Pose2{};
  initialized_ = false;
  resuming_session_ = false;
  has_last_odom_ = false;
  imu_dyaw_ = 0.0;
  imu_dt_accum_ = 0.0;
  has_imu_delta_ = false;
  gyro_bias_ = 0.0;
  P4_ = Eigen::Matrix4d::Zero();
  P4_(0, 0) = 1e-4;
  P4_(1, 1) = 1e-4;
  P4_(2, 2) = 1e-4;
  P4_(3, 3) = std::max(1e-6, cfg_.gyro_bias_init_var);
  next_submap_id_ = 0;
  loop_check_counter_ = 0;
  consecutive_match_failures_ = 0;
  global_loop_closures_ = 0;
  pending_global_loops_.clear();
  active_submaps_.clear();
  finished_submaps_.clear();
  field_lru_order_.clear();
  submap_spatial_hash_.clear();
  keyframes_.clear();
  graph_.clear();
  ++map_version_;
}

void MapperCore::onImuGyro(double wz, double dt_s)
{
  if (!std::isfinite(wz) || !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 1.0) {
    return;
  }
  imu_dyaw_ += wz * dt_s;
  imu_dt_accum_ += dt_s;
  has_imu_delta_ = true;
}

Scan MapperCore::preprocessScan(const Scan & raw_scan) const
{
  Scan filtered = cfg_.scan_filter.active() ?
    filter_scan(raw_scan, cfg_.scan_filter) :
    raw_scan;

  if (cfg_.scan_subsample <= 1 || filtered.points.size() <= 32) {
    return filtered;
  }

  Scan sub;
  const bool has_origins = (filtered.origins.size() == filtered.points.size());
  sub.points.reserve(filtered.points.size() / static_cast<std::size_t>(cfg_.scan_subsample) + 1);
  if (has_origins) {
    sub.origins.reserve(sub.points.capacity());
  }
  for (std::size_t i = 0; i < filtered.points.size();
    i += static_cast<std::size_t>(cfg_.scan_subsample))
  {
    sub.points.push_back(filtered.points[i]);
    if (has_origins) {
      sub.origins.push_back(filtered.origins[i]);
    }
  }
  return sub;
}

bool MapperCore::shouldInsertKeyframe(const Pose2 & pose) const
{
  if (!initialized_) {
    return true;
  }
  const double dist = std::hypot(pose.x - last_kf_pose_.x, pose.y - last_kf_pose_.y);
  const double dang = std::abs(wrap_angle(pose.theta - last_kf_pose_.theta));
  return dist >= cfg_.keyframe_dist_m || dang >= cfg_.keyframe_ang_rad;
}

Eigen::Matrix3d MapperCore::covarianceToInfo(const Cov3 & cov, double scale)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(0.5 * (cov + cov.transpose()));
  if (eig.info() != Eigen::Success) {
    return Eigen::Matrix3d::Identity() * 50.0 * scale;
  }
  Eigen::Vector3d inv_vals;
  for (int k = 0; k < 3; ++k) {
    const double v = std::clamp(eig.eigenvalues()(k), 1e-4, 25.0);
    inv_vals(k) = scale / v;
  }
  return eig.eigenvectors() * inv_vals.asDiagonal() * eig.eigenvectors().transpose();
}

MapperUpdate MapperCore::processScan(
  double stamp_s, const Scan & raw_scan, const Pose2 & odom_pose)
{
  Pose2 odom_delta{};
  bool has_odom = false;
  if (has_last_odom_) {
    odom_delta = last_odom_pose_.inverse() * odom_pose;
    has_odom = true;
  }
  last_odom_pose_ = odom_pose;
  has_last_odom_ = true;
  return processScanWithDelta(stamp_s, raw_scan, odom_delta, has_odom);
}

MapperUpdate MapperCore::processScanWithDelta(
  double stamp_s,
  const Scan & raw_scan,
  const Pose2 & odom_delta,
  bool has_odom)
{
  MapperUpdate out;
  const Scan scan = preprocessScan(raw_scan);
  if (scan.points.empty()) {
    out.pose = current_pose_;
    out.gyro_bias = gyro_bias_;
    out.total_loop_closures = static_cast<int>(graph_.numLoopEdges());
    out.num_finished_submaps = static_cast<int>(finished_submaps_.size());
    return out;
  }

  // 多会话续建首帧：在历史图上派生新的活跃子图与关键帧，不清空已有历史子图与位姿图
  if (resuming_session_) {
    imu_dyaw_ = 0.0;
    imu_dt_accum_ = 0.0;
    has_imu_delta_ = false;
    resuming_session_ = false;
    initialized_ = true;

    const int kf_id = graph_.addNode(current_pose_, /*fixed=*/false);
    SubmapRecord sm;
    sm.id = next_submap_id_++;
    sm.anchor_kf_id = kf_id;
    sm.anchor_pose_at_creation = current_pose_;
    sm.grid = std::make_shared<SubmapGrid>(sm.id, current_pose_, cfg_.submap);
    sm.grid->insertScan(current_pose_, scan);
    active_submaps_.push_back(std::move(sm));

    keyframes_.push_back({kf_id, stamp_s, active_submaps_.front().id, scan});
    last_kf_pose_ = current_pose_;
    resetPoseCovarianceKeepBias();

    out.pose = current_pose_;
    out.keyframe_inserted = true;
    out.keyframe_id = kf_id;
    out.match_score = 1.0;
    out.gyro_bias = gyro_bias_;
    out.total_loop_closures = static_cast<int>(graph_.numLoopEdges());
    out.num_finished_submaps = static_cast<int>(finished_submaps_.size());
    return out;
  }

  // 首帧初始化：创建第 0 个关键帧与第 0 个活跃子图
  if (!initialized_) {
    imu_dyaw_ = 0.0;
    imu_dt_accum_ = 0.0;
    has_imu_delta_ = false;

    current_pose_ = Pose2{0.0, 0.0, 0.0};
    last_kf_pose_ = current_pose_;
    const int kf_id = graph_.addNode(current_pose_, /*fixed=*/true);

    SubmapRecord sm;
    sm.id = next_submap_id_++;
    sm.anchor_kf_id = kf_id;
    sm.anchor_pose_at_creation = current_pose_;
    sm.grid = std::make_shared<SubmapGrid>(sm.id, current_pose_, cfg_.submap);
    sm.grid->insertScan(current_pose_, scan);
    active_submaps_.push_back(std::move(sm));

    keyframes_.push_back({kf_id, stamp_s, active_submaps_.front().id, scan});
    initialized_ = true;
    ++map_version_;

    out.pose = current_pose_;
    out.keyframe_inserted = true;
    out.keyframe_id = kf_id;
    out.match_score = 1.0;
    out.match_inlier_ratio = 1.0;
    out.known_overlap_ratio = 1.0;
    out.match_accepted = true;
    out.map_write_allowed = true;
    out.consecutive_match_failures = 0;
    out.gyro_bias = gyro_bias_;
    return out;
  }

  // 1. 消费 IMU 航向增量并构建运动先验（启用 IMU 时以去零偏陀螺角增量替代轮式旋转）
  const bool use_imu_step = cfg_.use_imu && has_imu_delta_ && imu_dt_accum_ > 1e-4;
  const double step_imu_dyaw = imu_dyaw_;
  const double step_imu_dt = imu_dt_accum_;
  imu_dyaw_ = 0.0;
  imu_dt_accum_ = 0.0;
  has_imu_delta_ = false;

  Pose2 pred_delta = has_odom ? odom_delta : Pose2{};
  if (use_imu_step) {
    pred_delta.theta = wrap_angle(step_imu_dyaw - gyro_bias_ * step_imu_dt);
  }
  const Pose2 prev_pose = current_pose_;
  const Pose2 prior_world = prev_pose * pred_delta;

  const auto & primary_sm = active_submaps_.front();

  // 将当前世界先验映射到主活跃子图创建时的刚体坐标系
  const Pose2 anchor_now = graph_.nodePose(primary_sm.anchor_kf_id);
  const Pose2 world_to_sm = primary_sm.anchor_pose_at_creation * anchor_now.inverse();
  const Pose2 sm_to_world = world_to_sm.inverse();
  const Pose2 prior_in_sm = world_to_sm * prior_world;

  MatchOptions mopt;
  mopt.window_lin = cfg_.match_window_lin;
  mopt.window_ang = cfg_.match_window_ang;
  mopt.step_lin = cfg_.match_step_lin;
  mopt.step_ang = cfg_.match_step_ang;
  mopt.huber_delta = cfg_.match_huber_delta;
  mopt.max_iterations = cfg_.match_max_iterations;

  // 增量位姿 + 陀螺零偏 4D 各向异性 EKF 预测 [x, y, theta, b_g]
  // 位姿块采用单步增量先验避免长走廊跨帧 y-theta 虚假耦合，b_g 块持续跨帧传播并经 -dt 耦合至航向
  const double ds = std::hypot(pred_delta.x, pred_delta.y);
  const double dth = std::abs(pred_delta.theta);
  const double q_trans = has_odom ?
    (cfg_.prior_trans_var + 0.01 * ds * ds) : 0.04;
  const double q_rot = use_imu_step ?
    (cfg_.imu_rot_var_per_rad * (dth + step_imu_dt)) :
    (has_odom ? (cfg_.prior_rot_var + 0.02 * dth * dth) : 0.04);

  const double bg_var_pred = std::clamp(
    P4_(3, 3) + (use_imu_step ? std::max(0.0, cfg_.gyro_bias_rw_var_per_s) * step_imu_dt : 0.0),
    1e-7, 0.25);

  Eigen::Matrix4d P4_pred = Eigen::Matrix4d::Zero();
  P4_pred(0, 0) = q_trans;
  P4_pred(1, 1) = q_trans;
  P4_pred(2, 2) = q_rot;
  P4_pred(3, 3) = bg_var_pred;
  if (use_imu_step) {
    P4_pred(2, 2) += step_imu_dt * step_imu_dt * bg_var_pred;
    P4_pred(2, 3) = -step_imu_dt * bg_var_pred;
    P4_pred(3, 2) = -step_imu_dt * bg_var_pred;
  }

  const MatchResult mr = primary_sm.grid->matchScan(prior_in_sm, scan, mopt);
  const double known_overlap = primary_sm.grid->computeKnownOverlapRatio(
    mr.valid ? mr.pose : prior_in_sm, scan);
  Pose2 est_world = prior_world;
  Cov3 match_cov = Cov3::Identity() * 0.04;
  const bool match_ok =
    mr.valid &&
    mr.score >= cfg_.min_match_score &&
    mr.inlier_ratio >= cfg_.min_match_inlier_ratio &&
    known_overlap >= cfg_.min_write_overlap_ratio;
  consecutive_match_failures_ = match_ok ? 0 : (consecutive_match_failures_ + 1);
  if (match_ok) {
    const Pose2 obs_world = sm_to_world * mr.pose;
    const double rc = std::cos(sm_to_world.theta);
    const double rs = std::sin(sm_to_world.theta);
    Eigen::Matrix3d R_sm2w = Eigen::Matrix3d::Identity();
    R_sm2w(0, 0) = rc;
    R_sm2w(0, 1) = -rs;
    R_sm2w(1, 0) = rs;
    R_sm2w(1, 1) = rc;
    const Cov3 R_world = 0.5 * (
      R_sm2w * mr.covariance * R_sm2w.transpose() +
      (R_sm2w * mr.covariance * R_sm2w.transpose()).transpose());
    match_cov = R_world;

    if (cfg_.use_anisotropic_prior_fusion && (has_odom || use_imu_step)) {
      const Eigen::Vector3d innov(
        obs_world.x - prior_world.x,
        obs_world.y - prior_world.y,
        wrap_angle(obs_world.theta - prior_world.theta));
      Cov3 S = P4_pred.topLeftCorner<3, 3>() + R_world;
      S = 0.5 * (S + S.transpose()) + Cov3::Identity() * 1e-9;
      Eigen::LDLT<Cov3> ldlt(S);
      const Eigen::Matrix<double, 3, 4> S_inv_HP = ldlt.solve(P4_pred.topRows<3>());
      if (ldlt.info() == Eigen::Success && S_inv_HP.allFinite()) {
        const Eigen::Matrix<double, 4, 3> K4 = S_inv_HP.transpose();
        const Eigen::Vector4d dx = K4 * innov;
        if (dx.allFinite()) {
          est_world = Pose2(
            prior_world.x + dx(0),
            prior_world.y + dx(1),
            wrap_angle(prior_world.theta + dx(2)));
          double scale_b = 1.0;
          if (use_imu_step) {
            const double next_b = std::clamp(
              gyro_bias_ + dx(3), -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
            if (std::abs(dx(3)) > 1e-12) {
              scale_b = std::clamp((next_b - gyro_bias_) / dx(3), 0.0, 1.0);
            }
            gyro_bias_ = next_b;
          } else {
            scale_b = 0.0;
          }
          Eigen::Matrix<double, 4, 3> K_eff = K4;
          K_eff.row(3) *= scale_b;
          Eigen::Matrix<double, 3, 4> H = Eigen::Matrix<double, 3, 4>::Zero();
          H.leftCols<3>() = Eigen::Matrix3d::Identity();
          const Eigen::Matrix4d I_KH = Eigen::Matrix4d::Identity() - K_eff * H;
          P4_ = I_KH * P4_pred * I_KH.transpose() + K_eff * R_world * K_eff.transpose();
          P4_ = 0.5 * (P4_ + P4_.transpose());
        } else {
          est_world = obs_world;
          P4_ = P4_pred;
        }
      } else {
        est_world = obs_world;
        P4_ = P4_pred;
      }
    } else {
      est_world = obs_world;
      resetPoseCovarianceKeepBias();
    }
  } else {
    P4_ = P4_pred;
  }
  out.match_score = mr.score;
  out.match_inlier_ratio = mr.inlier_ratio;
  out.known_overlap_ratio = known_overlap;
  out.match_accepted = match_ok;
  out.consecutive_match_failures = consecutive_match_failures_;

  current_pose_ = est_world;
  out.pose = current_pose_;
  out.gyro_bias = gyro_bias_;

  // 2. 独立写图门控与关键帧门控：匹配失败或已知区域重叠不足时仅输出预测位姿，禁止写图污染
  const bool allow_map_write = match_ok && (known_overlap >= cfg_.min_write_overlap_ratio);
  out.map_write_allowed = allow_map_write;
  if (!allow_map_write || !shouldInsertKeyframe(current_pose_)) {
    out.total_loop_closures = static_cast<int>(graph_.numLoopEdges());
    out.num_finished_submaps = static_cast<int>(finished_submaps_.size());
    return out;
  }

  // 3. 插入新关键帧与相邻位姿图边
  const int prev_kf_id = keyframes_.back().id;
  const Pose2 prev_kf_pose = graph_.nodePose(prev_kf_id);
  const int kf_id = graph_.addNode(current_pose_, /*fixed=*/false);

  PoseEdge2D odom_edge;
  odom_edge.from_id = prev_kf_id;
  odom_edge.to_id = kf_id;
  odom_edge.measurement = prev_kf_pose.inverse() * current_pose_;
  odom_edge.is_loop_closure = false;
  Eigen::Matrix3d base_info = Eigen::Matrix3d::Zero();
  base_info(0, 0) = cfg_.odom_info_xy;
  base_info(1, 1) = cfg_.odom_info_xy;
  base_info(2, 2) = cfg_.odom_info_theta;
  odom_edge.information = base_info + covarianceToInfo(match_cov, 0.25);
  graph_.addEdge(odom_edge);

  // 4. 更新全部活跃子图（双活跃交叠机制）
  for (auto & sm : active_submaps_) {
    const Pose2 sm_anchor_now = graph_.nodePose(sm.anchor_kf_id);
    const Pose2 pose_in_sm =
      sm.anchor_pose_at_creation * (sm_anchor_now.inverse() * current_pose_);
    sm.grid->insertScan(pose_in_sm, scan);
  }

  keyframes_.push_back({kf_id, stamp_s, active_submaps_.front().id, scan});
  last_kf_pose_ = current_pose_;
  ++map_version_;

  // 当最新活跃子图过半时，派生下一个交叠活跃子图
  if (active_submaps_.size() < 2 &&
    active_submaps_.back().grid->numInserts() >= cfg_.submap_num_scans / 2)
  {
    SubmapRecord next_sm;
    next_sm.id = next_submap_id_++;
    next_sm.anchor_kf_id = kf_id;
    next_sm.anchor_pose_at_creation = current_pose_;
    next_sm.grid = std::make_shared<SubmapGrid>(next_sm.id, current_pose_, cfg_.submap);
    next_sm.grid->insertScan(current_pose_, scan);
    active_submaps_.push_back(std::move(next_sm));
  }

  // 当最老活跃子图满帧时冻结；异步模式下将耗时的 MapField 构建推迟至后台线程
  bool submap_just_frozen = false;
  if (active_submaps_.front().grid->numInserts() >= cfg_.submap_num_scans) {
    SubmapRecord done = std::move(active_submaps_.front());
    active_submaps_.pop_front();
    done.grid->compressOnFreeze();
    if (!cfg_.async_loop_closure) {
      done.field = done.grid->freezeToMapField(
        cfg_.map_field_sigma, cfg_.loop_map_resolution_m);
      if (done.field && done.field->valid()) {
        field_lru_order_.push_back(done.id);
      }
    }
    const int frozen_id = done.id;
    finished_submaps_.push_back(std::move(done));
    enforceLoopFieldLru(frozen_id);
    indexFinishedSubmap(finished_submaps_.size() - 1u);
    submap_just_frozen = true;
  }

  // 5. 闭环检测：同步执行或标记由外层 AsyncLoopWorker 异步执行
  int new_loops = 0;
  const bool loop_due =
    (cfg_.enable_loop_closure &&
    !finished_submaps_.empty() &&
    (kf_id % std::max(1, cfg_.loop_check_every_n_keyframes) == 0)) ||
    (cfg_.async_loop_closure && submap_just_frozen);

  if (loop_due) {
    ++loop_check_counter_;
    const bool global_due =
      cfg_.enable_global_loop_fallback &&
      (loop_check_counter_ % std::max(1, cfg_.global_loop_every_n_checks) == 0);
    if (cfg_.async_loop_closure) {
      out.loop_check_due = true;
      out.global_loop_check_due = global_due;
    } else {
      new_loops = detectAndAddLoopClosures(kf_id, global_due);
      if (new_loops > 0) {
        graph_.optimize(cfg_.graph_opt);
        current_pose_ = graph_.nodePose(kf_id);
        last_kf_pose_ = current_pose_;
        resetPoseCovarianceKeepBias();
        rebuildSubmapSpatialHash();
      }
    }
  }

  out.pose = current_pose_;
  out.keyframe_inserted = true;
  out.keyframe_id = kf_id;
  out.new_loop_closures = new_loops;
  out.total_loop_closures = static_cast<int>(graph_.numLoopEdges());
  out.num_finished_submaps = static_cast<int>(finished_submaps_.size());
  return out;
}

std::int64_t MapperCore::spatialBucketKey(int bx, int by)
{
  return (static_cast<std::int64_t>(bx) << 32) ^
         static_cast<std::int64_t>(static_cast<std::uint32_t>(by));
}

Vec2 MapperCore::submapWorldCenter(std::size_t sm_idx) const
{
  const auto & sm = finished_submaps_[sm_idx];
  const Pose2 sm_anchor_opt = graph_.nodePose(sm.anchor_kf_id);
  const Pose2 sm_to_world = sm_anchor_opt * sm.anchor_pose_at_creation.inverse();
  const Vec2 sm_center_local = sm.grid->centerWorld();
  const double c = std::cos(sm_to_world.theta);
  const double s = std::sin(sm_to_world.theta);
  return Vec2(
    sm_to_world.x + c * sm_center_local.x() - s * sm_center_local.y(),
    sm_to_world.y + s * sm_center_local.x() + c * sm_center_local.y());
}

void MapperCore::indexFinishedSubmap(std::size_t sm_idx)
{
  const Vec2 cw = submapWorldCenter(sm_idx);
  const int bx = static_cast<int>(std::floor(cw.x() / spatial_cell_size_m_));
  const int by = static_cast<int>(std::floor(cw.y() / spatial_cell_size_m_));
  submap_spatial_hash_[spatialBucketKey(bx, by)].push_back(sm_idx);
}

void MapperCore::enforceLoopFieldLru(int keep_submap_id)
{
  if (cfg_.max_cached_loop_fields <= 0) {
    return;
  }
  const std::size_t cap = static_cast<std::size_t>(cfg_.max_cached_loop_fields);
  while (field_lru_order_.size() > cap) {
    const int evict_id = field_lru_order_.front();
    field_lru_order_.pop_front();
    if (evict_id == keep_submap_id) {
      field_lru_order_.push_back(evict_id);
      break;
    }
    for (auto & sm : finished_submaps_) {
      if (sm.id == evict_id) {
        sm.field.reset();
        break;
      }
    }
  }
}

void MapperCore::rebuildSubmapSpatialHash()
{
  submap_spatial_hash_.clear();
  for (std::size_t i = 0; i < finished_submaps_.size(); ++i) {
    indexFinishedSubmap(i);
  }
}

bool MapperCore::buildLoopJob(
  int kf_id, LoopJob & out, bool allow_global_fallback) const
{
  if (!cfg_.enable_loop_closure ||
    finished_submaps_.empty() ||
    active_submaps_.empty() ||
    kf_id < 0 ||
    static_cast<std::size_t>(kf_id) >= keyframes_.size())
  {
    return false;
  }

  const int cur_sm_id = active_submaps_.front().id;
  const Pose2 cur_pose = graph_.nodePose(kf_id);

  out = LoopJob{};
  out.kf_id = kf_id;
  out.scan = keyframes_[static_cast<std::size_t>(kf_id)].scan;
  out.match_opt.window_lin = cfg_.loop_window_lin;
  out.match_opt.window_ang = cfg_.loop_window_ang;
  out.match_opt.step_lin = cfg_.loop_step_lin;
  out.match_opt.step_ang = cfg_.loop_step_ang;
  out.match_opt.correlative_two_stage = false;
  out.match_opt.smooth_wall_back_unknown = false;
  out.match_opt.max_iterations = 20;
  out.match_opt.huber_delta = 0.10;
  out.match_opt.trim_dist = 0.40;
  out.match_opt.inlier_gate = 0.12;
  out.min_score = cfg_.loop_min_score;
  out.min_inlier_ratio = cfg_.loop_min_inlier_ratio;
  out.min_visibility = cfg_.loop_min_visibility;
  out.max_cov_eig = cfg_.loop_max_cov_eig;
  out.info_scale = cfg_.loop_info_scale;
  out.max_local_candidates_eval = cfg_.loop_max_local_candidates;
  out.max_loop_edges_per_job = cfg_.loop_max_edges_per_check;

  out.allow_global_fallback = allow_global_fallback && cfg_.enable_global_loop_fallback;
  out.global_beams_subsample = cfg_.global_loop_beams_subsample;
  out.global_max_time_ms = cfg_.global_loop_max_time_ms;
  out.global_min_score = cfg_.global_loop_min_score;
  out.global_min_inlier_ratio = cfg_.global_loop_min_inlier_ratio;
  out.global_min_visibility = cfg_.global_loop_min_visibility;
  out.global_min_peak_margin = cfg_.global_loop_min_peak_margin;
  out.global_max_candidates = cfg_.global_loop_max_candidates;

  struct DistCand
  {
    double dist;
    LoopCandidateSnapshot snap;
  };
  std::vector<DistCand> scored;

  if (cfg_.async_loop_closure || cfg_.loop_max_edges_per_check > 1) {
    out.run_async_opt = cfg_.async_loop_closure;
    out.graph_snapshot = graph_;
    out.graph_opt = cfg_.graph_opt;
  }

  // 通过 2D 空间哈希按检索半径 O(1) 收集候选子图索引（仅在全局无界兜底时全表扫描）
  std::vector<std::size_t> candidate_indices;
  const bool need_full_scan =
    out.allow_global_fallback && cfg_.global_loop_search_radius_m <= 0.0;
  if (need_full_scan) {
    candidate_indices.resize(finished_submaps_.size());
    for (std::size_t i = 0; i < finished_submaps_.size(); ++i) {
      candidate_indices[i] = i;
    }
  } else {
    const double query_r = out.allow_global_fallback ?
      std::max(cfg_.loop_search_radius_m, cfg_.global_loop_search_radius_m) :
      cfg_.loop_search_radius_m;
    const int r_cells = std::max(1, static_cast<int>(std::ceil(query_r / spatial_cell_size_m_)));
    const int cx = static_cast<int>(std::floor(cur_pose.x / spatial_cell_size_m_));
    const int cy = static_cast<int>(std::floor(cur_pose.y / spatial_cell_size_m_));
    for (int dy = -r_cells; dy <= r_cells; ++dy) {
      for (int dx = -r_cells; dx <= r_cells; ++dx) {
        const auto it = submap_spatial_hash_.find(spatialBucketKey(cx + dx, cy + dy));
        if (it != submap_spatial_hash_.end()) {
          candidate_indices.insert(
            candidate_indices.end(), it->second.begin(), it->second.end());
        }
      }
    }
  }

  for (std::size_t sm_idx : candidate_indices) {
    const auto & sm = finished_submaps_[sm_idx];
    if (cur_sm_id - sm.id < cfg_.loop_min_submap_gap) {
      continue;
    }
    if (!sm.field || !sm.field->valid()) {
      continue;
    }

    const Pose2 sm_anchor_opt = graph_.nodePose(sm.anchor_kf_id);
    const Vec2 sm_center_world = submapWorldCenter(sm_idx);
    const double dist = (cur_pose.trans() - sm_center_world).norm();
    const bool local_ok = (dist <= cfg_.loop_search_radius_m);
    const bool global_ok =
      out.allow_global_fallback &&
      (cfg_.global_loop_search_radius_m <= 0.0 || dist <= cfg_.global_loop_search_radius_m);

    if (!local_ok && !global_ok) {
      continue;
    }

    LoopCandidateSnapshot snap;
    snap.submap_id = sm.id;
    snap.anchor_kf_id = sm.anchor_kf_id;
    snap.anchor_pose_at_creation = sm.anchor_pose_at_creation;
    snap.prior_in_sm = sm.anchor_pose_at_creation * (sm_anchor_opt.inverse() * cur_pose);
    snap.local_window_eligible = local_ok;
    snap.dist_to_prior = dist;
    snap.field = sm.field;
    scored.push_back({dist, std::move(snap)});
  }

  out.candidates.reserve(scored.size());
  for (auto & item : scored) {
    out.candidates.push_back(std::move(item.snap));
  }
  return !out.candidates.empty();
}

int MapperCore::applyLoopClosureEdges(const std::vector<PoseEdge2D> & edges)
{
  int added = 0;
  for (const auto & e : edges) {
    if (e.from_id >= 0 && e.to_id >= 0 &&
      static_cast<std::size_t>(e.from_id) < graph_.numNodes() &&
      static_cast<std::size_t>(e.to_id) < graph_.numNodes() &&
      e.from_id != e.to_id)
    {
      graph_.addEdge(e);
      ++added;
    }
  }
  if (added > 0) {
    (void)optimizeGraph();
  }
  return added;
}

std::vector<PendingSubmapBuild> MapperCore::takePendingSubmapBuilds()
{
  std::vector<PendingSubmapBuild> out;
  for (auto & sm : finished_submaps_) {
    if (!sm.build_dispatched && (!sm.field || !sm.field->valid()) &&
      sm.grid && !sm.grid->empty())
    {
      sm.build_dispatched = true;
      out.push_back({sm.id, cfg_.map_field_sigma, cfg_.loop_map_resolution_m, sm.grid});
    }
  }
  return out;
}

bool MapperCore::verifyGlobalLoopConsistency(const PoseEdge2D & edge)
{
  // 全局闭环兜底要求至少两条近邻关键帧闭环在当前位姿图几何下成对一致（拦截对称走廊单帧 180° 假闭环）
  const Pose2 cur_from = graph_.nodePose(edge.from_id);
  const Pose2 cur_to = graph_.nodePose(edge.to_id);
  const Pose2 pred_to_world = cur_from * edge.measurement;
  const Pose2 corr_new = pred_to_world * cur_to.inverse();

  bool confirmed = false;
  for (const auto & prev : pending_global_loops_) {
    if (prev.to_id == edge.to_id) {
      continue;
    }
    if (std::abs(edge.to_id - prev.to_id) > 25) {
      continue;
    }
    const Pose2 prev_from = graph_.nodePose(prev.from_id);
    const Pose2 prev_to = graph_.nodePose(prev.to_id);
    const Pose2 prev_pred_to = prev_from * prev.measurement;
    const Pose2 corr_prev = prev_pred_to * prev_to.inverse();
    const Pose2 diff = corr_prev.inverse() * corr_new;
    if (std::hypot(diff.x, diff.y) <= 0.50 && std::abs(wrap_angle(diff.theta)) <= 0.20) {
      confirmed = true;
      break;
    }
  }
  pending_global_loops_.push_back({edge.from_id, edge.to_id, edge.measurement});
  while (pending_global_loops_.size() > 12u) {
    pending_global_loops_.pop_front();
  }
  return confirmed;
}

int MapperCore::applyAsyncLoopResults(const std::vector<LoopWorkerResult> & results)
{
  // 1. 回挂后台已构建完成的子图 MapField
  for (const auto & r : results) {
    for (const auto & bf : r.built_fields) {
      if (!bf.second || !bf.second->valid()) {
        continue;
      }
      for (auto & sm : finished_submaps_) {
        if (sm.id == bf.first) {
          sm.field = bf.second;
          field_lru_order_.push_back(sm.id);
          enforceLoopFieldLru(sm.id);
          break;
        }
      }
    }
  }

  // 2. 插入新闭环边并直接应用后台稀疏 LM 求解结果（前端 O(N) 刚体尾段传播，零求解阻塞）
  int added = 0;
  const std::vector<Pose2> * latest_poses = nullptr;
  for (const auto & r : results) {
    if (!r.found) {
      continue;
    }
    const auto & e = r.edge;
    if (e.from_id >= 0 && e.to_id >= 0 &&
      static_cast<std::size_t>(e.from_id) < graph_.numNodes() &&
      static_cast<std::size_t>(e.to_id) < graph_.numNodes() &&
      e.from_id != e.to_id)
    {
      if (r.used_global_fallback && !verifyGlobalLoopConsistency(e)) {
        continue;
      }
      graph_.addEdge(e);
      ++added;
      if (r.used_global_fallback) {
        ++global_loop_closures_;
      }
      for (const auto & ex : r.extra_edges) {
        if (ex.from_id >= 0 && ex.to_id >= 0 &&
          static_cast<std::size_t>(ex.from_id) < graph_.numNodes() &&
          static_cast<std::size_t>(ex.to_id) < graph_.numNodes() &&
          ex.from_id != ex.to_id)
        {
          graph_.addEdge(ex);
          ++added;
        }
      }
      if (!r.optimized_poses.empty() && r.optimized_poses.size() <= graph_.numNodes()) {
        latest_poses = &r.optimized_poses;
      }
    }
  }
  if (added == 0) {
    return 0;
  }

  if (latest_poses != nullptr) {
    const std::size_t n_opt = latest_poses->size();
    const Pose2 old_anchor = graph_.nodePose(static_cast<int>(n_opt - 1u));
    const Pose2 new_anchor = (*latest_poses)[n_opt - 1u];
    const Pose2 tail_corr = new_anchor * old_anchor.inverse();
    for (std::size_t i = 0; i < n_opt; ++i) {
      graph_.setNodePose(static_cast<int>(i), (*latest_poses)[i]);
    }
    const std::size_t n_total = graph_.numNodes();
    for (std::size_t k = n_opt; k < n_total; ++k) {
      graph_.setNodePose(
        static_cast<int>(k), tail_corr * graph_.nodePose(static_cast<int>(k)));
    }
    current_pose_ = tail_corr * current_pose_;
    if (!keyframes_.empty()) {
      last_kf_pose_ = graph_.nodePose(keyframes_.back().id);
      resetPoseCovarianceKeepBias();
    }
    rebuildSubmapSpatialHash();
    ++map_version_;
  } else {
    (void)optimizeGraph();
  }
  return added;
}

int MapperCore::detectAndAddLoopClosures(int kf_id, bool allow_global_fallback)
{
  LoopJob job;
  if (!buildLoopJob(kf_id, job, allow_global_fallback)) {
    return 0;
  }

  const LoopWorkerResult res =
    AsyncLoopWorker::evaluateJob(job, *loop_matcher_, *loop_fine_matcher_);
  if (!res.found) {
    return 0;
  }
  if (res.used_global_fallback && !verifyGlobalLoopConsistency(res.edge)) {
    return 0;
  }
  graph_.addEdge(res.edge);
  int added = 1;
  for (const auto & ex : res.extra_edges) {
    if (ex.from_id >= 0 && ex.to_id >= 0 &&
      static_cast<std::size_t>(ex.from_id) < graph_.numNodes() &&
      static_cast<std::size_t>(ex.to_id) < graph_.numNodes() &&
      ex.from_id != ex.to_id)
    {
      graph_.addEdge(ex);
      ++added;
    }
  }
  if (res.used_global_fallback) {
    ++global_loop_closures_;
  }
  return added;
}

PoseGraphStats MapperCore::optimizeGraph()
{
  Pose2 rel_since_last_kf{};
  if (!keyframes_.empty()) {
    rel_since_last_kf = last_kf_pose_.inverse() * current_pose_;
  }
  const PoseGraphStats stats = graph_.optimize(cfg_.graph_opt);
  if (!keyframes_.empty()) {
    last_kf_pose_ = graph_.nodePose(keyframes_.back().id);
    current_pose_ = last_kf_pose_ * rel_since_last_kf;
    current_pose_.theta = wrap_angle(current_pose_.theta);
    resetPoseCovarianceKeepBias();
  }
  rebuildSubmapSpatialHash();
  ++map_version_;
  return stats;
}

GlobalMapSnapshot MapperCore::captureGlobalMapSnapshot() const
{
  GlobalMapSnapshot snap;
  snap.version = map_version_;
  snap.resolution = std::max(1e-3, cfg_.submap.resolution);
  snap.occ_thresh = cfg_.submap.occ_thresh;
  snap.free_thresh = cfg_.submap.free_thresh;
  if (keyframes_.empty() && finished_submaps_.empty()) {
    return snap;
  }

  snap.slices.reserve(finished_submaps_.size() + active_submaps_.size());
  for (const auto & sm : finished_submaps_) {
    if (!sm.grid || sm.grid->empty()) {
      continue;
    }
    GlobalMapSubmapSlice sl;
    sl.immutable_grid = sm.grid;
    sl.width = sm.grid->width();
    sl.height = sm.grid->height();
    sl.origin_x = sm.grid->originX();
    sl.origin_y = sm.grid->originY();
    sl.resolution = sm.grid->resolution();
    const Pose2 anchor_now = graph_.nodePose(sm.anchor_kf_id);
    sl.sm_to_world = anchor_now * sm.anchor_pose_at_creation.inverse();
    snap.slices.push_back(std::move(sl));
  }
  for (const auto & sm : active_submaps_) {
    if (!sm.grid || sm.grid->empty()) {
      continue;
    }
    GlobalMapSubmapSlice sl;
    sl.copied_prob_u8 = sm.grid->quantizedProbData();
    sl.width = sm.grid->width();
    sl.height = sm.grid->height();
    sl.origin_x = sm.grid->originX();
    sl.origin_y = sm.grid->originY();
    sl.resolution = sm.grid->resolution();
    const Pose2 anchor_now = graph_.nodePose(sm.anchor_kf_id);
    sl.sm_to_world = anchor_now * sm.anchor_pose_at_creation.inverse();
    snap.slices.push_back(std::move(sl));
  }
  return snap;
}

OccupancyGrid MapperCore::buildGlobalMapFromSnapshot(const GlobalMapSnapshot & snap)
{
  const ScopedThreadName scoped_name("smap_mapbuild");
  if (snap.slices.empty()) {
    return OccupancyGrid{};
  }

  struct StitchedSubmap
  {
    const std::uint8_t * p8{nullptr};
    int sw{0};
    int sh{0};
    double s_ox{0.0};
    double s_oy{0.0};
    double s_inv_res{1.0};
    Pose2 w2sm{};
    double min_wx{0.0}, min_wy{0.0}, max_wx{0.0}, max_wy{0.0};
  };
  std::vector<StitchedSubmap> items;
  items.reserve(snap.slices.size());

  double g_min_x = std::numeric_limits<double>::infinity();
  double g_min_y = std::numeric_limits<double>::infinity();
  double g_max_x = -std::numeric_limits<double>::infinity();
  double g_max_y = -std::numeric_limits<double>::infinity();

  for (const auto & sl : snap.slices) {
    const std::uint8_t * p8 = sl.immutable_grid ?
      sl.immutable_grid->quantizedProbData().data() :
      sl.copied_prob_u8.data();
    const std::size_t expected =
      static_cast<std::size_t>(std::max(0, sl.width)) *
      static_cast<std::size_t>(std::max(0, sl.height));
    if (p8 == nullptr || expected == 0u) {
      continue;
    }
    const Pose2 & sm_to_w = sl.sm_to_world;
    const Pose2 w_to_sm = sm_to_w.inverse();
    const double sx0 = sl.origin_x;
    const double sy0 = sl.origin_y;
    const double sx1 = sx0 + static_cast<double>(sl.width) * sl.resolution;
    const double sy1 = sy0 + static_cast<double>(sl.height) * sl.resolution;
    const double c = std::cos(sm_to_w.theta);
    const double sn = std::sin(sm_to_w.theta);

    const double cx_arr[4] = {sx0, sx1, sx0, sx1};
    const double cy_arr[4] = {sy0, sy0, sy1, sy1};
    StitchedSubmap item;
    item.p8 = p8;
    item.sw = sl.width;
    item.sh = sl.height;
    item.s_ox = sl.origin_x;
    item.s_oy = sl.origin_y;
    item.s_inv_res = 1.0 / std::max(1e-3, sl.resolution);
    item.w2sm = w_to_sm;
    item.min_wx = std::numeric_limits<double>::infinity();
    item.min_wy = std::numeric_limits<double>::infinity();
    item.max_wx = -std::numeric_limits<double>::infinity();
    item.max_wy = -std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
      const double wx = sm_to_w.x + c * cx_arr[k] - sn * cy_arr[k];
      const double wy = sm_to_w.y + sn * cx_arr[k] + c * cy_arr[k];
      item.min_wx = std::min(item.min_wx, wx);
      item.min_wy = std::min(item.min_wy, wy);
      item.max_wx = std::max(item.max_wx, wx);
      item.max_wy = std::max(item.max_wy, wy);
    }
    g_min_x = std::min(g_min_x, item.min_wx);
    g_min_y = std::min(g_min_y, item.min_wy);
    g_max_x = std::max(g_max_x, item.max_wx);
    g_max_y = std::max(g_max_y, item.max_wy);
    items.push_back(item);
  }
  if (items.empty()) {
    return OccupancyGrid{};
  }

  const double res = std::max(1e-3, snap.resolution);
  const double inv_res = 1.0 / res;
  const int min_ix = static_cast<int>(std::floor(g_min_x * inv_res));
  const int min_iy = static_cast<int>(std::floor(g_min_y * inv_res));
  const int max_ix = static_cast<int>(std::ceil(g_max_x * inv_res));
  const int max_iy = static_cast<int>(std::ceil(g_max_y * inv_res));
  const int W = std::max(1, max_ix - min_ix + 1);
  const int H = std::max(1, max_iy - min_iy + 1);
  const double ox = static_cast<double>(min_ix) * res;
  const double oy = static_cast<double>(min_iy) * res;

  std::array<float, 256> u8_to_lo{};
  for (int v = 0; v <= 254; ++v) {
    const double p = std::clamp(static_cast<double>(v) / 254.0, 1e-4, 1.0 - 1e-4);
    u8_to_lo[static_cast<std::size_t>(v)] = static_cast<float>(std::log(p / (1.0 - p)));
  }
  u8_to_lo[255] = 0.0f;

  const std::size_t n_cells = static_cast<std::size_t>(W) * static_cast<std::size_t>(H);
  std::vector<float> sum_lo(n_cells, 0.0f);
  std::vector<std::uint16_t> hit_cnt(n_cells, 0u);

  for (const auto & it : items) {
    const int gx0 = std::max(0, static_cast<int>(std::floor((it.min_wx - ox) * inv_res)));
    const int gy0 = std::max(0, static_cast<int>(std::floor((it.min_wy - oy) * inv_res)));
    const int gx1 = std::min(W - 1, static_cast<int>(std::ceil((it.max_wx - ox) * inv_res)));
    const int gy1 = std::min(H - 1, static_cast<int>(std::ceil((it.max_wy - oy) * inv_res)));

    const double c = std::cos(it.w2sm.theta);
    const double sn = std::sin(it.w2sm.theta);
    const double step_sx = c * res * it.s_inv_res;
    const double step_sy = sn * res * it.s_inv_res;

    for (int gy = gy0; gy <= gy1; ++gy) {
      const double wy = oy + (static_cast<double>(gy) + 0.5) * res;
      const double wx0 = ox + (static_cast<double>(gx0) + 0.5) * res;
      double sx_f = (it.w2sm.x + c * wx0 - sn * wy - it.s_ox) * it.s_inv_res;
      double sy_f = (it.w2sm.y + sn * wx0 + c * wy - it.s_oy) * it.s_inv_res;
      const std::size_t dst_row = static_cast<std::size_t>(gy) * static_cast<std::size_t>(W);
      for (int gx = gx0; gx <= gx1; ++gx) {
        const int sx = static_cast<int>(std::floor(sx_f));
        const int sy = static_cast<int>(std::floor(sy_f));
        if (static_cast<unsigned>(sx) < static_cast<unsigned>(it.sw) &&
          static_cast<unsigned>(sy) < static_cast<unsigned>(it.sh))
        {
          const std::uint8_t v =
            it.p8[static_cast<std::size_t>(sy) * static_cast<std::size_t>(it.sw) + sx];
          if (v != 255u) {
            const std::size_t dst_idx = dst_row + static_cast<std::size_t>(gx);
            sum_lo[dst_idx] += u8_to_lo[v];
            ++hit_cnt[dst_idx];
          }
        }
        sx_f += step_sx;
        sy_f += step_sy;
      }
    }
  }

  OccupancyGrid grid;
  grid.width = W;
  grid.height = H;
  grid.resolution = res;
  grid.origin_x = ox;
  grid.origin_y = oy;
  grid.cells.assign(n_cells, static_cast<std::int8_t>(-1));

  auto to_lo = [](double pr) {
      const double c = std::clamp(pr, 1e-4, 1.0 - 1e-4);
      return static_cast<float>(std::log(c / (1.0 - c)));
    };
  const float lo_occ = to_lo(snap.occ_thresh);
  const float lo_free = to_lo(snap.free_thresh);
  for (std::size_t i = 0; i < n_cells; ++i) {
    if (hit_cnt[i] == 0u) {
      continue;
    }
    const float avg_lo = sum_lo[i] / static_cast<float>(hit_cnt[i]);
    if (avg_lo >= lo_occ) {
      grid.cells[i] = 100;
    } else if (avg_lo <= lo_free) {
      grid.cells[i] = 0;
    }
  }
  return grid;
}

OccupancyGrid MapperCore::buildGlobalMap(bool force_reproject) const
{
  const ScopedThreadName scoped_name("smap_mapbuild");
  if (keyframes_.empty() && finished_submaps_.empty()) {
    return OccupancyGrid{};
  }
  if (force_reproject) {
    SubmapGrid global_grid(-1, Pose2{}, cfg_.submap);
    for (const auto & kf : keyframes_) {
      global_grid.insertScan(graph_.nodePose(kf.id), kf.scan);
    }
    return global_grid.toOccupancyGrid();
  }
  return buildGlobalMapFromSnapshot(captureGlobalMapSnapshot());
}

bool MapperCore::saveMapYaml(const std::string & base_path, std::string & err)
{
  optimizeGraph();
  const OccupancyGrid grid = buildGlobalMap(cfg_.final_map_reproject);
  if (grid.width <= 0 || grid.height <= 0) {
    err = "MapperCore::saveMapYaml: empty global map";
    return false;
  }
  return save_map_yaml(grid, base_path, err);
}

namespace
{

constexpr char kSsmapMagic[8] = {'S', 'S', 'M', 'A', 'P', '0', '0', '1'};
constexpr std::uint32_t kSsmapVersion = 1u;

std::uint32_t fnv1a_update(std::uint32_t hash, const void * data, std::size_t n)
{
  const auto * bytes = static_cast<const std::uint8_t *>(data);
  for (std::size_t i = 0; i < n; ++i) {
    hash ^= static_cast<std::uint32_t>(bytes[i]);
    hash *= 16777619u;
  }
  return hash;
}

template<typename T>
bool write_pod(std::ostream & os, const T & v, std::uint32_t & crc)
{
  crc = fnv1a_update(crc, &v, sizeof(T));
  return static_cast<bool>(os.write(reinterpret_cast<const char *>(&v), sizeof(T)));
}

template<typename T>
bool read_pod(std::istream & is, T & v, std::uint32_t & crc)
{
  if (!is.read(reinterpret_cast<char *>(&v), sizeof(T))) {
    return false;
  }
  crc = fnv1a_update(crc, &v, sizeof(T));
  return true;
}

}  // namespace

bool MapperCore::saveSession(const std::string & ssmap_path, std::string & err)
{
  if (ssmap_path.empty()) {
    err = "MapperCore::saveSession: empty path";
    return false;
  }
  optimizeGraph();

  std::vector<const SubmapRecord *> all_sms;
  all_sms.reserve(finished_submaps_.size() + active_submaps_.size());
  for (const auto & sm : finished_submaps_) {
    if (sm.grid && !sm.grid->empty()) {
      all_sms.push_back(&sm);
    }
  }
  for (const auto & sm : active_submaps_) {
    if (sm.grid && !sm.grid->empty()) {
      all_sms.push_back(&sm);
    }
  }
  if (graph_.numNodes() == 0u || all_sms.empty()) {
    err = "MapperCore::saveSession: empty graph or submaps";
    return false;
  }

  std::ofstream ofs(ssmap_path, std::ios::binary | std::ios::trunc);
  if (!ofs) {
    err = "MapperCore::saveSession: cannot open file for writing";
    return false;
  }

  std::uint32_t crc = 2166136261u;
  ofs.write(kSsmapMagic, sizeof(kSsmapMagic));
  crc = fnv1a_update(crc, kSsmapMagic, sizeof(kSsmapMagic));

  const std::uint32_t ver = kSsmapVersion;
  const double res = cfg_.submap.resolution;
  const std::int32_t next_sm_id = next_submap_id_;
  const std::uint32_t n_nodes = static_cast<std::uint32_t>(graph_.numNodes());
  const std::uint32_t n_edges = static_cast<std::uint32_t>(graph_.numEdges());
  const std::uint32_t n_sms = static_cast<std::uint32_t>(all_sms.size());

  bool ok = write_pod(ofs, ver, crc) &&
    write_pod(ofs, res, crc) &&
    write_pod(ofs, next_sm_id, crc) &&
    write_pod(ofs, n_nodes, crc) &&
    write_pod(ofs, n_edges, crc) &&
    write_pod(ofs, n_sms, crc);

  for (std::uint32_t i = 0; i < n_nodes && ok; ++i) {
    const Pose2 p = graph_.nodePose(static_cast<int>(i));
    const std::uint8_t fixed = graph_.isNodeFixed(static_cast<int>(i)) ? 1u : 0u;
    ok = write_pod(ofs, p.x, crc) &&
      write_pod(ofs, p.y, crc) &&
      write_pod(ofs, p.theta, crc) &&
      write_pod(ofs, fixed, crc);
  }

  for (const auto & e : graph_.edges()) {
    if (!ok) {break;}
    const std::int32_t fid = e.from_id;
    const std::int32_t tid = e.to_id;
    const std::uint8_t is_loop = e.is_loop_closure ? 1u : 0u;
    ok = write_pod(ofs, fid, crc) &&
      write_pod(ofs, tid, crc) &&
      write_pod(ofs, e.measurement.x, crc) &&
      write_pod(ofs, e.measurement.y, crc) &&
      write_pod(ofs, e.measurement.theta, crc);
    for (int r = 0; r < 3 && ok; ++r) {
      for (int c = 0; c < 3 && ok; ++c) {
        const double v = e.information(r, c);
        ok = write_pod(ofs, v, crc);
      }
    }
    ok = ok && write_pod(ofs, is_loop, crc);
  }

  for (const SubmapRecord * sm : all_sms) {
    if (!ok) {break;}
    const SubmapGrid & sg = *sm->grid;
    const std::int32_t sid = sm->id;
    const std::int32_t akf = sm->anchor_kf_id;
    const std::int32_t w = sg.width();
    const std::int32_t h = sg.height();
    const std::int32_t ni = sg.numInserts();
    const double ox = sg.originX();
    const double oy = sg.originY();
    const double sres = sg.resolution();
    const auto & p8 = sg.quantizedProbData();
    ok = write_pod(ofs, sid, crc) &&
      write_pod(ofs, akf, crc) &&
      write_pod(ofs, w, crc) &&
      write_pod(ofs, h, crc) &&
      write_pod(ofs, ni, crc) &&
      write_pod(ofs, sm->anchor_pose_at_creation.x, crc) &&
      write_pod(ofs, sm->anchor_pose_at_creation.y, crc) &&
      write_pod(ofs, sm->anchor_pose_at_creation.theta, crc) &&
      write_pod(ofs, ox, crc) &&
      write_pod(ofs, oy, crc) &&
      write_pod(ofs, sres, crc);
    if (ok && !p8.empty()) {
      crc = fnv1a_update(crc, p8.data(), p8.size());
      ok = static_cast<bool>(
        ofs.write(reinterpret_cast<const char *>(p8.data()),
          static_cast<std::streamsize>(p8.size())));
    }
  }

  ok = ok && static_cast<bool>(ofs.write(reinterpret_cast<const char *>(&crc), sizeof(crc)));
  ofs.flush();
  if (!ok || !ofs.good()) {
    err = "MapperCore::saveSession: write failed";
    return false;
  }
  return true;
}

bool MapperCore::loadSession(
  const std::string & ssmap_path,
  std::string & err,
  const Pose2 & resume_pose_hint,
  bool has_resume_hint)
{
  std::ifstream ifs(ssmap_path, std::ios::binary);
  if (!ifs) {
    err = "MapperCore::loadSession: cannot open file";
    return false;
  }

  char magic[8]{};
  if (!ifs.read(magic, sizeof(magic)) || std::memcmp(magic, kSsmapMagic, sizeof(magic)) != 0) {
    err = "MapperCore::loadSession: invalid magic header";
    return false;
  }
  std::uint32_t crc = fnv1a_update(2166136261u, magic, sizeof(magic));

  std::uint32_t ver = 0u;
  double res = 0.05;
  std::int32_t next_sm_id = 0;
  std::uint32_t n_nodes = 0u;
  std::uint32_t n_edges = 0u;
  std::uint32_t n_sms = 0u;
  if (!read_pod(ifs, ver, crc) || ver != kSsmapVersion ||
    !read_pod(ifs, res, crc) || res <= 0.0 ||
    !read_pod(ifs, next_sm_id, crc) ||
    !read_pod(ifs, n_nodes, crc) || n_nodes == 0u ||
    !read_pod(ifs, n_edges, crc) ||
    !read_pod(ifs, n_sms, crc) || n_sms == 0u)
  {
    err = "MapperCore::loadSession: invalid header fields";
    return false;
  }

  PoseGraph2D loaded_graph;
  for (std::uint32_t i = 0; i < n_nodes; ++i) {
    double x = 0.0, y = 0.0, th = 0.0;
    std::uint8_t fixed = 0u;
    if (!read_pod(ifs, x, crc) || !read_pod(ifs, y, crc) ||
      !read_pod(ifs, th, crc) || !read_pod(ifs, fixed, crc))
    {
      err = "MapperCore::loadSession: truncated node data";
      return false;
    }
    loaded_graph.addNode(Pose2{x, y, th}, fixed != 0u);
  }

  for (std::uint32_t i = 0; i < n_edges; ++i) {
    std::int32_t fid = 0, tid = 0;
    PoseEdge2D e;
    std::uint8_t is_loop = 0u;
    if (!read_pod(ifs, fid, crc) || !read_pod(ifs, tid, crc) ||
      !read_pod(ifs, e.measurement.x, crc) ||
      !read_pod(ifs, e.measurement.y, crc) ||
      !read_pod(ifs, e.measurement.theta, crc))
    {
      err = "MapperCore::loadSession: truncated edge data";
      return false;
    }
    e.from_id = fid;
    e.to_id = tid;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        double v = 0.0;
        if (!read_pod(ifs, v, crc)) {
          err = "MapperCore::loadSession: truncated edge info";
          return false;
        }
        e.information(r, c) = v;
      }
    }
    if (!read_pod(ifs, is_loop, crc)) {
      err = "MapperCore::loadSession: truncated edge flag";
      return false;
    }
    e.is_loop_closure = (is_loop != 0u);
    loaded_graph.addEdge(e);
  }

  std::vector<SubmapRecord> loaded_sms;
  loaded_sms.reserve(n_sms);
  for (std::uint32_t i = 0; i < n_sms; ++i) {
    std::int32_t sid = 0, akf = 0, w = 0, h = 0, ni = 0;
    Pose2 ap{};
    double ox = 0.0, oy = 0.0, sres = 0.05;
    if (!read_pod(ifs, sid, crc) || !read_pod(ifs, akf, crc) ||
      !read_pod(ifs, w, crc) || !read_pod(ifs, h, crc) ||
      !read_pod(ifs, ni, crc) ||
      !read_pod(ifs, ap.x, crc) || !read_pod(ifs, ap.y, crc) ||
      !read_pod(ifs, ap.theta, crc) ||
      !read_pod(ifs, ox, crc) || !read_pod(ifs, oy, crc) ||
      !read_pod(ifs, sres, crc) || w <= 0 || h <= 0 || sres <= 0.0)
    {
      err = "MapperCore::loadSession: truncated submap header";
      return false;
    }
    const std::size_t n_bytes = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    std::vector<std::uint8_t> p8(n_bytes);
    if (!ifs.read(reinterpret_cast<char *>(p8.data()), static_cast<std::streamsize>(n_bytes))) {
      err = "MapperCore::loadSession: truncated submap payload";
      return false;
    }
    crc = fnv1a_update(crc, p8.data(), p8.size());

    SubmapConfig sc = cfg_.submap;
    sc.resolution = sres;
    SubmapRecord rec;
    rec.id = sid;
    rec.anchor_kf_id = akf;
    rec.anchor_pose_at_creation = ap;
    rec.grid = SubmapGrid::fromCompressed(sid, ap, sc, w, h, ox, oy, ni, std::move(p8));
    if (!cfg_.async_loop_closure) {
      rec.field = rec.grid->freezeToMapField(
        cfg_.map_field_sigma, cfg_.loop_map_resolution_m);
    }
    loaded_sms.push_back(std::move(rec));
  }

  std::uint32_t stored_crc = 0u;
  if (!ifs.read(reinterpret_cast<char *>(&stored_crc), sizeof(stored_crc)) ||
    stored_crc != crc)
  {
    err = "MapperCore::loadSession: checksum mismatch";
    return false;
  }

  reset();
  cfg_.submap.resolution = res;
  graph_ = std::move(loaded_graph);
  finished_submaps_ = std::move(loaded_sms);
  next_submap_id_ = std::max(next_sm_id, static_cast<int>(finished_submaps_.size()));
  for (const auto & sm : finished_submaps_) {
    if (sm.field && sm.field->valid()) {
      field_lru_order_.push_back(sm.id);
    }
  }
  enforceLoopFieldLru();
  rebuildSubmapSpatialHash();

  current_pose_ = has_resume_hint ?
    resume_pose_hint :
    graph_.nodePose(static_cast<int>(graph_.numNodes() - 1u));
  last_kf_pose_ = current_pose_;
  initialized_ = true;
  resuming_session_ = true;
  ++map_version_;
  return true;
}

}  // namespace sloc
