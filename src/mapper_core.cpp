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

#include "scan_localizer/mapper_core.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sloc
{

MapperCore::MapperCore(const MapperConfig & cfg)
: cfg_(cfg)
{
  cfg_.submap_num_scans = std::max(6, cfg_.submap_num_scans);
  cfg_.scan_subsample = std::max(1, cfg_.scan_subsample);
  loop_matcher_ = std::make_shared<ComposedMatcher>(
    std::make_shared<CorrelativeMatcher>(),
    std::make_shared<FieldGnMatcher>());
}

void MapperCore::reset()
{
  current_pose_ = Pose2{};
  last_kf_pose_ = Pose2{};
  last_odom_pose_ = Pose2{};
  initialized_ = false;
  has_last_odom_ = false;
  next_submap_id_ = 0;
  active_submaps_.clear();
  finished_submaps_.clear();
  keyframes_.clear();
  graph_.clear();
}

Scan MapperCore::preprocessScan(const Scan & raw_scan) const
{
  Scan filtered = cfg_.scan_filter.active()
    ? filter_scan(raw_scan, cfg_.scan_filter)
    : raw_scan;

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
    out.total_loop_closures = static_cast<int>(graph_.numLoopEdges());
    out.num_finished_submaps = static_cast<int>(finished_submaps_.size());
    return out;
  }

  // 首帧初始化：创建第 0 个关键帧与第 0 个活跃子图
  if (!initialized_) {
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

    out.pose = current_pose_;
    out.keyframe_inserted = true;
    out.keyframe_id = kf_id;
    out.match_score = 1.0;
    return out;
  }

  // 1. 先验预测 + Scan-to-Submap 配准（在最老的活跃子图坐标系中匹配）
  const Pose2 prior_world = has_odom ? (current_pose_ * odom_delta) : current_pose_;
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

  const MatchResult mr = primary_sm.grid->matchScan(prior_in_sm, scan, mopt);
  Pose2 est_world = prior_world;
  Cov3 match_cov = Cov3::Identity() * 0.04;
  if (mr.valid && mr.score >= cfg_.min_match_score) {
    est_world = sm_to_world * mr.pose;
    match_cov = mr.covariance;
    out.match_score = mr.score;
  } else {
    out.match_score = mr.score;
  }

  current_pose_ = est_world;
  out.pose = current_pose_;

  // 2. 关键帧门控：未达位移/转角门限则仅跟踪不插入
  if (!shouldInsertKeyframe(current_pose_)) {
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
  // 融合前端匹配各向异性信息与基础里程计信息，保证退化方向仍有界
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

  // 当最老活跃子图满帧时冻结并构建 MapField（供后续 B&B / 宽窗闭环搜索）
  if (active_submaps_.front().grid->numInserts() >= cfg_.submap_num_scans) {
    SubmapRecord done = std::move(active_submaps_.front());
    active_submaps_.pop_front();
    done.field = done.grid->freezeToMapField(cfg_.map_field_sigma);
    finished_submaps_.push_back(std::move(done));
  }

  // 5. 闭环检测与图优化
  int new_loops = 0;
  if (cfg_.enable_loop_closure &&
    !finished_submaps_.empty() &&
    (kf_id % std::max(1, cfg_.loop_check_every_n_keyframes) == 0))
  {
    new_loops = detectAndAddLoopClosures(kf_id, scan);
    if (new_loops > 0) {
      graph_.optimize(cfg_.graph_opt);
      current_pose_ = graph_.nodePose(kf_id);
      last_kf_pose_ = current_pose_;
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

int MapperCore::detectAndAddLoopClosures(int kf_id, const Scan & scan)
{
  const int cur_sm_id = active_submaps_.front().id;
  const Pose2 cur_pose = graph_.nodePose(kf_id);
  int added = 0;

  MatchOptions lopt;
  lopt.window_lin = cfg_.loop_window_lin;
  lopt.window_ang = cfg_.loop_window_ang;
  lopt.step_lin = cfg_.loop_step_lin;
  lopt.step_ang = cfg_.loop_step_ang;
  lopt.correlative_two_stage = false;  // 粗捕获后直接交由 FieldGnMatcher 精修
  lopt.max_iterations = 20;
  lopt.huber_delta = 0.10;
  lopt.trim_dist = 0.40;
  lopt.inlier_gate = 0.12;

  for (const auto & sm : finished_submaps_) {
    if (cur_sm_id - sm.id < cfg_.loop_min_submap_gap) {
      continue;
    }
    if (!sm.field || !sm.field->valid()) {
      continue;
    }

    // 计算该冻结子图在当前优化坐标系下的中心位置，做空间近邻过滤
    const Pose2 sm_anchor_opt = graph_.nodePose(sm.anchor_kf_id);
    const Pose2 sm_to_world = sm_anchor_opt * sm.anchor_pose_at_creation.inverse();
    const Vec2 sm_center_local = sm.grid->centerWorld();
    const double c = std::cos(sm_to_world.theta);
    const double s = std::sin(sm_to_world.theta);
    const Vec2 sm_center_world(
      sm_to_world.x + c * sm_center_local.x() - s * sm_center_local.y(),
      sm_to_world.y + s * sm_center_local.x() + c * sm_center_local.y());

    const double dist = (cur_pose.trans() - sm_center_world).norm();
    if (dist > cfg_.loop_search_radius_m) {
      continue;
    }

    // 在冻结子图创建坐标系中运行宽窗 Correlative → Field-GN 闭环匹配
    const Pose2 prior_in_sm = sm.anchor_pose_at_creation * (sm_anchor_opt.inverse() * cur_pose);
    const MatchResult mr = loop_matcher_->match(*sm.field, prior_in_sm, scan, lopt);
    if (!mr.valid ||
      mr.score < cfg_.loop_min_score ||
      mr.inlier_ratio < cfg_.loop_min_inlier_ratio)
    {
      continue;
    }

    // 复用 beam_physics 穿墙可见性门控，彻底拦截反向/错位假闭环
    const BeamPhysicsStats bp = evaluate_beam_physics(
      *sm.field, mr.pose, scan, lopt.inlier_gate, /*check_occupied=*/true);
    if (bp.wall_visibility < cfg_.loop_min_visibility) {
      continue;
    }

    // 构造从子图锚点关键帧到当前关键帧的精确相对闭环约束
    PoseEdge2D loop_edge;
    loop_edge.from_id = sm.anchor_kf_id;
    loop_edge.to_id = kf_id;
    loop_edge.measurement = sm.anchor_pose_at_creation.inverse() * mr.pose;
    loop_edge.information = covarianceToInfo(mr.covariance, cfg_.loop_info_scale);
    loop_edge.is_loop_closure = true;
    graph_.addEdge(loop_edge);
    ++added;
    // 单帧最多采纳 1 条最强候选闭环，控制后端计算开销
    break;
  }

  return added;
}

PoseGraphStats MapperCore::optimizeGraph()
{
  const PoseGraphStats stats = graph_.optimize(cfg_.graph_opt);
  if (!keyframes_.empty()) {
    current_pose_ = graph_.nodePose(keyframes_.back().id);
    last_kf_pose_ = current_pose_;
  }
  return stats;
}

OccupancyGrid MapperCore::buildGlobalMap() const
{
  if (keyframes_.empty()) {
    return OccupancyGrid{};
  }
  SubmapGrid global_grid(-1, Pose2{}, cfg_.submap);
  for (const auto & kf : keyframes_) {
    global_grid.insertScan(graph_.nodePose(kf.id), kf.scan);
  }
  return global_grid.toOccupancyGrid();
}

bool MapperCore::saveMapYaml(const std::string & base_path, std::string & err)
{
  optimizeGraph();
  const OccupancyGrid grid = buildGlobalMap();
  if (grid.width <= 0 || grid.height <= 0) {
    err = "MapperCore::saveMapYaml: empty global map";
    return false;
  }
  return save_map_yaml(grid, base_path, err);
}

}  // namespace sloc
