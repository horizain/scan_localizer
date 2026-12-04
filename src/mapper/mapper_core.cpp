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

#include "scan_slam/mapper/mapper_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <utility>

#include "scan_slam/common/thread_utils.hpp"

namespace sloc
{

namespace
{

// 旋转不变 2D 激光几何描述子（25 维，L2 归一化）：
//   [0..15]: 16 环径向距离直方图（0~16 m，每环 1 m，完全旋转不变）
//   [16..24]: 36 扇区均值测距的 DFT 幅值谱 |D_0|..|D_8|（由圆移位定理严格旋转不变）
MapperCore::ScanDescriptor computeScanDescriptor(const Scan & scan)
{
  MapperCore::ScanDescriptor desc{};
  desc.fill(0.0f);
  if (scan.points.empty()) {
    return desc;
  }
  constexpr double kMaxR = 16.0;
  constexpr int kRings = 16;
  constexpr int kSectors = 36;
  std::array<float, kRings> ring_hist{};
  ring_hist.fill(0.0f);
  std::array<float, kSectors> sector_sum{};
  std::array<int, kSectors> sector_cnt{};
  sector_sum.fill(0.0f);
  sector_cnt.fill(0);

  const double inv_n = 1.0 / static_cast<double>(scan.points.size());
  for (const auto & pt : scan.points) {
    const double r = std::hypot(pt.x(), pt.y());
    if (r < 0.05) {
      continue;
    }
    const double rc = std::min(r, kMaxR - 1e-4);
    const int rb = std::clamp(static_cast<int>(rc), 0, kRings - 1);
    ring_hist[static_cast<std::size_t>(rb)] += static_cast<float>(inv_n);

    double ang = std::atan2(pt.y(), pt.x());
    if (ang < 0.0) {
      ang += 2.0 * kPi;
    }
    const int sb = std::clamp(
      static_cast<int>(ang * (static_cast<double>(kSectors) / (2.0 * kPi))),
      0, kSectors - 1);
    sector_sum[static_cast<std::size_t>(sb)] += static_cast<float>(rc / kMaxR);
    sector_cnt[static_cast<std::size_t>(sb)] += 1;
  }

  std::array<double, kSectors> sector_r{};
  for (int m = 0; m < kSectors; ++m) {
    sector_r[static_cast<std::size_t>(m)] = (sector_cnt[static_cast<std::size_t>(m)] > 0) ?
      (static_cast<double>(sector_sum[static_cast<std::size_t>(m)]) /
      static_cast<double>(sector_cnt[static_cast<std::size_t>(m)])) : 0.0;
  }

  for (int i = 0; i < kRings; ++i) {
    desc[static_cast<std::size_t>(i)] = ring_hist[static_cast<std::size_t>(i)];
  }
  constexpr double kTwoPiOverM = 2.0 * kPi / static_cast<double>(kSectors);
  for (int k = 0; k < 9; ++k) {
    double re = 0.0;
    double im = 0.0;
    for (int m = 0; m < kSectors; ++m) {
      const double phi = kTwoPiOverM * static_cast<double>(k * m);
      re += sector_r[static_cast<std::size_t>(m)] * std::cos(phi);
      im -= sector_r[static_cast<std::size_t>(m)] * std::sin(phi);
    }
    desc[static_cast<std::size_t>(kRings + k)] =
      static_cast<float>(std::hypot(re, im) / static_cast<double>(kSectors));
  }

  double norm2 = 0.0;
  for (float v : desc) {
    norm2 += static_cast<double>(v) * static_cast<double>(v);
  }
  if (norm2 > 1e-12) {
    const float inv_norm = static_cast<float>(1.0 / std::sqrt(norm2));
    for (float & v : desc) {
      v *= inv_norm;
    }
  }
  return desc;
}

double descriptorCosineSim(
  const MapperCore::ScanDescriptor & a,
  const MapperCore::ScanDescriptor & b)
{
  double dot = 0.0;
  for (std::size_t i = 0; i < MapperCore::kDescriptorDim; ++i) {
    dot += static_cast<double>(a[i]) * static_cast<double>(b[i]);
  }
  return std::clamp(dot, 0.0, 1.0);
}


std::uint32_t compute_match_fault_flags(
  const MatchResult & mr, double known_overlap, bool match_ok,
  bool rapid_turn_guard_trip, bool allow_map_write, const MapperConfig & cfg)
{
  std::uint32_t f = MapFaultFlag::kNone;
  if (!match_ok) {
    f |= MapFaultFlag::kMatchFailed;
    if (!mr.valid || mr.score < cfg.min_match_score) {f |= MapFaultFlag::kLowScore;}
    if (!mr.valid || mr.inlier_ratio < cfg.min_match_inlier_ratio) {f |= MapFaultFlag::kLowInlier;}
    if (known_overlap < cfg.min_write_overlap_ratio) {f |= MapFaultFlag::kLowOverlap;}
  }
  if (rapid_turn_guard_trip) {f |= MapFaultFlag::kRapidTurnWriteGuard;}
  if (!allow_map_write) {f |= MapFaultFlag::kWriteBlocked;}
  return f;
}
}  // namespace

MapperCore::MapperCore(const MapperConfig & cfg)
: cfg_(cfg), online_calib_(cfg.online_calib)
{
  cfg_.submap_num_scans = std::max(6, cfg_.submap_num_scans);
  if (cfg_.use_intensity_frontend || cfg_.use_intensity_loop) {
    cfg_.submap.use_intensity_layer = true;
  }
  intensity_loop_index_ = IntensityLoopIndex(cfg_.intensity_loop);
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
  kf_imu_dyaw_ = 0.0;
  kf_imu_dt_ = 0.0;
  has_imu_tilt_ = false;
  imu_roll_ = 0.0;
  imu_pitch_ = 0.0;
  gyro_bias_ = 0.0;
  imu_scale_fault_ = false;
  imu_scale_anomaly_streak_ = 0;
  last_imu_scale_ratio_ = 1.0;
  P4_ = Eigen::Matrix4d::Zero();
  P4_(0, 0) = 1e-4;
  P4_(1, 1) = 1e-4;
  P4_(2, 2) = 1e-4;
  P4_(3, 3) = std::max(1e-6, cfg_.gyro_bias_init_var);
  next_submap_id_ = 0;
  loop_check_counter_ = 0;
  last_global_trigger_kf_ = -1;
  next_global_confirm_only_ = false;
  consecutive_match_failures_ = 0;
  global_loop_closures_ = 0;
  pruned_submaps_ = 0;
  online_calib_.reset();
  bev_index_.clear();
  intensity_loop_index_.clear();
  intensity_diag_ = IntensityDiagnostics{};
  ct_time_offset_s_ = 0.0;
  calib_odom_accum_ = Pose2{};
  pending_global_loops_.clear();
  pending_local_loops_.clear();
  active_submaps_.clear();
  finished_submaps_.clear();
  field_lru_order_.clear();
  submap_spatial_hash_.clear();
  keyframes_.clear();
  graph_.clear();
  ++map_version_;
}

void MapperCore::checkImuScaleAnomaly(
  double scan_dyaw, double step_imu_dyaw, double step_imu_dt,
  const Pose2 & eff_odom_delta, bool has_odom, double inlier_ratio,
  std::uint32_t & fault_flags)
{
  if (!cfg_.use_imu || !cfg_.enable_imu_scale_guard || imu_scale_fault_) {
    return;
  }
  const double abs_scan_dyaw = std::abs(scan_dyaw);
  const bool odom_agrees = !has_odom || (
    std::abs(eff_odom_delta.theta) >= 0.02 &&
    std::abs(wrap_angle(scan_dyaw - eff_odom_delta.theta)) <=
    0.35 * abs_scan_dyaw + 0.015);
  const bool lidar_confident = has_odom || (inlier_ratio >= 0.65);
  if (abs_scan_dyaw < 0.03 || !odom_agrees || !lidar_confident) {
    return;
  }
  const double raw_ratio = step_imu_dyaw / scan_dyaw;
  const double deb_ratio =
    wrap_angle(step_imu_dyaw - gyro_bias_ * step_imu_dt) / scan_dyaw;
  const bool raw_bad = (raw_ratio < 0.55 || raw_ratio > 1.65);
  const bool deb_bad = (deb_ratio < 0.55 || deb_ratio > 1.65);
  // 仅当陀螺零偏处于合理静态范围 (<=0.15 rad/s) 时允许去偏比例豁免，防止被尺度误差拉爆的假零偏掩盖异常
  const bool bad_scale = raw_bad && (deb_bad || std::abs(gyro_bias_) > 0.15);
  if (bad_scale) {
    ++imu_scale_anomaly_streak_;
    last_imu_scale_ratio_ = raw_ratio;
    const int trip_n = has_odom ? 5 : 8;
    if (imu_scale_anomaly_streak_ >= trip_n) {
      imu_scale_fault_ = true;
      gyro_bias_ = 0.0;
      P4_(3, 3) = cfg_.gyro_bias_init_var;
      kf_imu_dyaw_ = 0.0;
      kf_imu_dt_ = 0.0;
      fault_flags |= MapFaultFlag::kImuScaleAnomaly;
    }
  } else {
    imu_scale_anomaly_streak_ = 0;
  }
}

void MapperCore::maybeAddImuPoseEdge(int prev_kf_id, int kf_id, double odom_meas_theta)
{
  const double kf_imu_odom_diff = std::abs(wrap_angle(kf_imu_dyaw_ - odom_meas_theta));
  const bool imu_edge_consistent =
    kf_imu_odom_diff <= std::max(0.08, 0.35 * std::abs(odom_meas_theta));
  if (cfg_.use_imu && !imu_scale_fault_ && imu_edge_consistent &&
    kf_imu_dt_ > 1e-4 && kf_imu_dt_ <= 10.0 && P4_(3, 3) <= 0.02)
  {
    PoseEdge2D imu_edge;
    imu_edge.from_id = prev_kf_id;
    imu_edge.to_id = kf_id;
    imu_edge.measurement = Pose2(0.0, 0.0, wrap_angle(kf_imu_dyaw_));
    imu_edge.is_loop_closure = false;
    imu_edge.information = Eigen::Matrix3d::Zero();
    const double imu_var = std::max(
      1e-4, cfg_.imu_rot_var_per_rad * std::abs(kf_imu_dyaw_) + 5.0e-4 * kf_imu_dt_);
    imu_edge.information(2, 2) = std::clamp(1.0 / imu_var, 20.0, 120.0);
    graph_.addEdge(imu_edge);
  }
  kf_imu_dyaw_ = 0.0;
  kf_imu_dt_ = 0.0;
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

void MapperCore::onImuTilt(double roll_rad, double pitch_rad)
{
  if (!std::isfinite(roll_rad) || !std::isfinite(pitch_rad)) {
    return;
  }
  imu_roll_ = roll_rad;
  imu_pitch_ = pitch_rad;
  has_imu_tilt_ = true;
}

Scan MapperCore::preprocessScan(const Scan & raw_scan) const
{
  Scan filtered = cfg_.scan_filter.active() ?
    filter_scan(raw_scan, cfg_.scan_filter) :
    raw_scan;
  if (cfg_.enable_tilt_projection && has_imu_tilt_) {
    filtered = project_scan_horizontal(filtered, imu_roll_, imu_pitch_);
  }

  // 自适应 2D 空间网格均匀降采样：针对 40Hz 高密雷达（如 1080 束）消除近密远疏权重偏斜并提速
  if (cfg_.scan_voxel_size_m > 1e-3 &&
    static_cast<int>(filtered.points.size()) > std::max(64, cfg_.scan_voxel_min_points))
  {
    const double inv_v = 1.0 / cfg_.scan_voxel_size_m;
    const bool has_org = (filtered.origins.size() == filtered.points.size());
    const bool has_int = filtered.hasIntensities();
    const bool has_sid = (filtered.sensor_ids.size() == filtered.points.size());
    std::unordered_map<std::int64_t, std::size_t> seen_voxels;
    seen_voxels.reserve(filtered.points.size() / 2u);
    Scan vox;
    vox.points.reserve(filtered.points.size() / 2u);
    if (has_org) {
      vox.origins.reserve(filtered.points.size() / 2u);
    }
    if (has_int) {
      vox.intensities.reserve(filtered.points.size() / 2u);
    }
    if (has_sid) {
      vox.sensor_ids.reserve(filtered.points.size() / 2u);
    }
    for (std::size_t i = 0; i < filtered.points.size(); ++i) {
      const Vec2 & pt = filtered.points[i];
      if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) {
        continue;
      }
      const int vx_i = static_cast<int>(std::floor(pt.x() * inv_v));
      const int vy_i = static_cast<int>(std::floor(pt.y() * inv_v));
      const std::int64_t key = spatialBucketKey(vx_i, vy_i);
      if (seen_voxels.emplace(key, i).second) {
        vox.points.push_back(pt);
        if (has_org) {
          vox.origins.push_back(filtered.origins[i]);
        }
        if (has_int) {
          vox.intensities.push_back(filtered.intensities[i]);
        }
        if (has_sid) {
          vox.sensor_ids.push_back(filtered.sensor_ids[i]);
        }
      }
    }
    if (vox.points.size() >= 32u) {
      filtered = std::move(vox);
    }
  }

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

Eigen::Matrix3d MapperCore::buildOdomEdgeInformation(
  const Pose2 & prev_kf_pose,
  const Cov3 & match_cov,
  const MapperConfig & cfg)
{
  Eigen::Matrix3d base_info = Eigen::Matrix3d::Zero();
  base_info(0, 0) = cfg.odom_info_xy;
  base_info(1, 1) = cfg.odom_info_xy;
  base_info(2, 2) = cfg.odom_info_theta;
  if (!cfg.anisotropic_odom_info) {
    return base_info + covarianceToInfo(match_cov, 0.25);
  }
  const double pc = std::cos(prev_kf_pose.theta);
  const double ps = std::sin(prev_kf_pose.theta);
  Eigen::Matrix3d R_w2p = Eigen::Matrix3d::Identity();
  R_w2p(0, 0) = pc;
  R_w2p(0, 1) = ps;
  R_w2p(1, 0) = -ps;
  R_w2p(1, 1) = pc;
  const Eigen::Matrix3d cov_local = 0.5 * (
    R_w2p * match_cov * R_w2p.transpose() +
    (R_w2p * match_cov * R_w2p.transpose()).transpose());
  const Eigen::Matrix2d C2 = cov_local.topLeftCorner<2, 2>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig2(C2);
  if (eig2.info() == Eigen::Success) {
    const double v_min = std::max(1e-6, eig2.eigenvalues()(0));
    const double v_max = eig2.eigenvalues()(1);
    if (v_max / v_min > 12.0 && v_max >= 0.35) {
      const double floor_xy = std::max(1.0, cfg.odom_info_floor_xy);
      const double ceil_xy = std::max(floor_xy, cfg.odom_info_xy);
      const double ratio = v_max / v_min;
      const double alpha = std::clamp((ratio - 12.0) / 16.0, 0.0, 1.0);
      const double w_tang = ceil_xy - alpha * (ceil_xy - floor_xy);
      Eigen::Vector2d w_xy(ceil_xy, w_tang);
      base_info.topLeftCorner<2, 2>() =
        eig2.eigenvectors() * w_xy.asDiagonal() * eig2.eigenvectors().transpose();
    }
  }
  return base_info + covarianceToInfo(cov_local, 0.25);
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

bool MapperCore::refineContinuousTimeScan(
  double stamp_s,
  const Scan & raw_scan,
  const std::vector<double> & rel_times_s,
  const Pose2 & odom_delta,
  bool has_odom,
  double vx, double vy, double wz,
  const std::vector<ImuGyroSample> & imu_samples,
  Scan & out_deskewed_scan)
{
  if (!cfg_.use_continuous_time_frontend || !initialized_ ||
    active_submaps_.empty() || !active_submaps_.front().grid ||
    active_submaps_.front().grid->numInserts() < 2 ||
    rel_times_s.size() != raw_scan.points.size())
  {
    return false;
  }
  const auto & primary_sm = active_submaps_.front();
  const Pose2 anchor_now = graph_.nodePose(primary_sm.anchor_kf_id);
  const Pose2 world_to_sm = primary_sm.anchor_pose_at_creation * anchor_now.inverse();
  const Pose2 prior_world = has_odom ? (current_pose_ * odom_delta) : current_pose_;
  const Pose2 prior_in_sm = world_to_sm * prior_world;

  ContinuousTimeSe2Spline spline(cfg_.ct_frontend);
  const ContinuousTimeResult ct = spline.optimizeScan(
    *primary_sm.grid, stamp_s, raw_scan, rel_times_s,
    prior_in_sm, vx, vy, wz, gyro_bias_, imu_samples, ct_time_offset_s_);
  if (!ct.valid) {
    return false;
  }
  if (cfg_.ct_frontend.estimate_time_offset) {
    ct_time_offset_s_ = 0.85 * ct_time_offset_s_ + 0.15 * ct.estimated_time_offset_s;
  }
  out_deskewed_scan = ct.deskewed_scan;
  return true;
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
    out.fault_flags |= MapFaultFlag::kEmptyScan;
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
    sm.descriptors.push_back(computeScanDescriptor(scan));
    sm.member_kfs = std::make_shared<std::vector<SubmapMemberKf>>();
    sm.member_kfs->push_back({kf_id, current_pose_});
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
    sm.descriptors.push_back(computeScanDescriptor(scan));
    sm.member_kfs = std::make_shared<std::vector<SubmapMemberKf>>();
    sm.member_kfs->push_back({kf_id, current_pose_});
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

  // 1. 消费 IMU 航向增量并构建运动先验（启用 IMU 且未触发尺度异常熔断时替代轮式旋转）
  const bool has_raw_imu_step = cfg_.use_imu && has_imu_delta_ && imu_dt_accum_ > 1e-4;
  const bool use_imu_step = has_raw_imu_step && !imu_scale_fault_;
  const double step_imu_dyaw = imu_dyaw_;
  const double step_imu_dt = imu_dt_accum_;
  imu_dyaw_ = 0.0;
  imu_dt_accum_ = 0.0;
  has_imu_delta_ = false;

  // 陀螺零偏尚未收敛（P_bg > 0.02）且存在里程计时，先验航向暂用里程计避免未标定零偏污染首子图，
  // 同时继续由激光航向增量驱动 4D EKF 快速收敛零偏；收敛后立即切回无打滑 IMU 航向先验。
  Pose2 eff_odom_delta = odom_delta;
  if (has_odom && cfg_.apply_online_odom_scale_calib && online_calib_.config().enabled) {
    const OnlineCalibStatus cst = online_calib_.status();
    const auto min_n = static_cast<std::uint64_t>(std::max(1, cfg_.online_calib.min_samples));
    if (cst.linear_samples >= min_n &&
      cst.odom_linear_scale >= 0.80 && cst.odom_linear_scale <= 1.25)
    {
      eff_odom_delta.x *= cst.odom_linear_scale;
      eff_odom_delta.y *= cst.odom_linear_scale;
    }
    if (cst.angular_samples >= min_n &&
      cst.odom_angular_scale >= 0.80 && cst.odom_angular_scale <= 1.25)
    {
      eff_odom_delta.theta = wrap_angle(eff_odom_delta.theta * cst.odom_angular_scale);
    }
  }
  const bool imu_bias_ready = (!has_odom) || (P4_(3, 3) <= 0.02);
  Pose2 pred_delta = has_odom ? eff_odom_delta : Pose2{};
  if (use_imu_step && imu_bias_ready) {
    const double debiased_dyaw = wrap_angle(step_imu_dyaw - gyro_bias_ * step_imu_dt);
    pred_delta.theta = debiased_dyaw;
    kf_imu_dyaw_ = wrap_angle(kf_imu_dyaw_ + debiased_dyaw);
    kf_imu_dt_ += step_imu_dt;
  }
  const Pose2 prev_pose = current_pose_;
  const Pose2 prior_world = prev_pose * pred_delta;

  const auto & primary_sm = active_submaps_.front();

  // 将当前世界先验映射到主活跃子图创建时的刚体坐标系
  const Pose2 anchor_now = graph_.nodePose(primary_sm.anchor_kf_id);
  const Pose2 world_to_sm = primary_sm.anchor_pose_at_creation * anchor_now.inverse();
  const Pose2 sm_to_world = world_to_sm.inverse();
  const Pose2 prior_in_sm = world_to_sm * prior_world;

  const double dth_motion = std::abs(pred_delta.theta);
  MatchOptions mopt;
  mopt.window_lin = cfg_.match_window_lin;
  // 仅在急转弯帧（单步旋转 > 0.15 rad）适度放宽角搜索窗，平稳帧与平移窗保持完全不变
  mopt.window_ang = (dth_motion > 0.15) ?
    std::max(cfg_.match_window_ang, std::min(0.35, 0.35 * dth_motion + 0.12)) :
    cfg_.match_window_ang;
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
  const double q_rot = (use_imu_step && imu_bias_ready) ?
    std::max(cfg_.imu_rot_var_floor, cfg_.imu_rot_var_per_rad * (dth + step_imu_dt)) :
    (has_odom ? (cfg_.prior_rot_var + 0.02 * dth * dth) : 0.04);

  const double bg_var_pred = std::clamp(
    P4_(3, 3) + (use_imu_step ? std::max(0.0, cfg_.gyro_bias_rw_var_per_s) * step_imu_dt : 0.0),
    1e-7, 4.0);

  Eigen::Matrix4d P4_pred = Eigen::Matrix4d::Zero();
  P4_pred(0, 0) = q_trans;
  P4_pred(1, 1) = q_trans;
  P4_pred(2, 2) = q_rot;
  P4_pred(3, 3) = bg_var_pred;
  if (use_imu_step && imu_bias_ready) {
    P4_pred(2, 2) += step_imu_dt * step_imu_dt * bg_var_pred;
    P4_pred(2, 3) = -step_imu_dt * bg_var_pred;
    P4_pred(3, 2) = -step_imu_dt * bg_var_pred;
  }

  MatchResult mr = primary_sm.grid->matchScan(prior_in_sm, scan, mopt);
  double known_overlap = primary_sm.grid->computeKnownOverlapRatio(
    mr.valid ? mr.pose : prior_in_sm, scan);
  bool match_ok =
    mr.valid &&
    mr.score >= cfg_.min_match_score &&
    mr.inlier_ratio >= cfg_.min_match_inlier_ratio &&
    known_overlap >= cfg_.min_write_overlap_ratio;

  // 里程计航向异常跳变（如冻结缓冲后突发 >35° 转角）或常规窗口配准失败时，启用宽窗自恢复
  // （仅在 >35° 异常航向跳变时额外尝试零跳变种子 prev_in_sm，避免普通帧回吸）
  const bool anomalous_rot_jump = has_odom && (dth > 0.60);
  if (anomalous_rot_jump) {
    out.fault_flags |= MapFaultFlag::kAnomalousRotJump;
  }
  bool used_recovery = false;
  if (anomalous_rot_jump || !match_ok) {
    MatchOptions rec_opt = mopt;
    rec_opt.window_lin = std::max(cfg_.match_window_lin, 0.55);
    rec_opt.window_ang = std::max(cfg_.match_window_ang, 0.60);
    rec_opt.step_lin = std::max(cfg_.match_step_lin, 0.08);
    rec_opt.step_ang = std::max(cfg_.match_step_ang, 0.05);
    const double min_rec_score = cfg_.min_match_score;

    auto try_seed = [&](const Pose2 & seed_sm) {
        const MatchResult cand = primary_sm.grid->matchScan(seed_sm, scan, rec_opt);
        if (!cand.valid) {
          return;
        }
        const double cand_ov = primary_sm.grid->computeKnownOverlapRatio(cand.pose, scan);
        const double min_rec_inlier = anomalous_rot_jump ?
          cfg_.min_match_inlier_ratio : std::max(cfg_.min_match_inlier_ratio, 0.40);
        const bool cand_ok =
          cand.score >= min_rec_score &&
          cand.inlier_ratio >= min_rec_inlier &&
          cand_ov >= cfg_.min_write_overlap_ratio;
        if (cand_ok && (!match_ok || cand.score > mr.score + 0.03)) {
          mr = cand;
          known_overlap = cand_ov;
          match_ok = true;
          used_recovery = true;
        }
      };

    if (!match_ok) {
      try_seed(prior_in_sm);
    }
    if (anomalous_rot_jump) {
      const Pose2 prev_in_sm = world_to_sm * prev_pose;
      try_seed(prev_in_sm);
    }
    if (used_recovery) {
      // 异常跳变或宽窗恢复帧放宽先验方差，信任激光观测避免被坏里程计拉偏
      P4_pred(0, 0) = std::max(P4_pred(0, 0), 0.25 * ds * ds + 0.04);
      P4_pred(1, 1) = std::max(P4_pred(1, 1), 0.25 * ds * ds + 0.04);
      P4_pred(2, 2) = std::max(P4_pred(2, 2), 0.25 * dth * dth + 0.04);
    }
  }

  // 可选反射纹理前端切向修正（仅在几何协方差明确出现走廊弱平移方向时触发三道硬锁修正）
  if (match_ok && cfg_.use_intensity_frontend && scan.hasIntensities()) {
    const Eigen::Matrix2d C_xy = mr.covariance.topLeftCorner<2, 2>();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig_c(C_xy);
    if (eig_c.info() == Eigen::Success) {
      const double v_min = std::max(1e-6, eig_c.eigenvalues()(0));
      const double v_max = eig_c.eigenvalues()(1);
      if (v_max / v_min > 12.5 && v_max >= 0.5) {
        const Eigen::Vector2d tdir = eig_c.eigenvectors().col(1);
        const auto ti_fe0 = std::chrono::steady_clock::now();
        const IntensityRefineResult ir = primary_sm.grid->refineTangentialWithIntensity(
          mr.pose, scan, tdir, cfg_.intensity_frontend);
        const auto ti_fe1 = std::chrono::steady_clock::now();
        ++intensity_diag_.frontend_eval_frames;
        intensity_diag_.frontend_total_ms +=
          std::chrono::duration<double, std::milli>(ti_fe1 - ti_fe0).count();
        if (ir.reason == IntensityRefineReason::kMultipeakAmbiguous ||
          ir.reason == IntensityRefineReason::kWallDisagree)
        {
          ++intensity_diag_.frontend_multipeak_abstains;
          out.fault_flags |= MapFaultFlag::kIntensityMultipeakAbstain;
        }
        if (ir.accepted) {
          ++intensity_diag_.frontend_accepted_frames;
          const Pose2 shifted(
            mr.pose.x + ir.delta_s_m * tdir.x(),
            mr.pose.y + ir.delta_s_m * tdir.y(),
            mr.pose.theta);
          if (primary_sm.grid->computeKnownOverlapRatio(shifted, scan) >=
            cfg_.min_write_overlap_ratio)
          {
            mr.pose = shifted;
            // 用标定后的切向方差替换退化膨胀方差，法向与航向严格保持几何估计
            const double new_var = std::min(v_max, ir.sigma_s_m * ir.sigma_s_m);
            const Eigen::Vector3d u3(tdir.x(), tdir.y(), 0.0);
            mr.covariance.noalias() -= (v_max - new_var) * (u3 * u3.transpose());
          }
        }
      }
    }
  }

  Pose2 est_world = prior_world;
  Cov3 match_cov = Cov3::Identity() * 0.04;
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
          double warmup_bg_var = bg_var_pred;
          if (use_imu_step && imu_bias_ready) {
            const double raw_b = gyro_bias_ + dx(3);
            const double next_b = std::clamp(
              raw_b, -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
            if (std::abs(raw_b) > cfg_.max_gyro_bias + 1e-9) {out.fault_flags |= MapFaultFlag::kGyroBiasSaturated;}
            if (std::abs(dx(3)) > 1e-12) {
              scale_b = std::clamp((next_b - gyro_bias_) / dx(3), 0.0, 1.0);
            }
            gyro_bias_ = next_b;
          } else if (use_imu_step && !imu_bias_ready) {
            scale_b = 0.0;
            const double scan_dyaw = wrap_angle(est_world.theta - prev_pose.theta);
            const double imu_innov = wrap_angle(
              scan_dyaw - (step_imu_dyaw - gyro_bias_ * step_imu_dt));
            const double h_b = -step_imu_dt;
            const double s_b = h_b * h_b * bg_var_pred + R_world(2, 2) + cfg_.imu_rot_var_floor;
            const double k_b = (bg_var_pred * h_b) / std::max(1e-9, s_b);
            const double raw_b = gyro_bias_ + k_b * imu_innov;
            if (std::abs(raw_b) > cfg_.max_gyro_bias + 1e-9) {out.fault_flags |= MapFaultFlag::kGyroBiasSaturated;}
            gyro_bias_ = std::clamp(raw_b, -cfg_.max_gyro_bias, cfg_.max_gyro_bias);
            warmup_bg_var = std::clamp((1.0 - k_b * h_b) * bg_var_pred, 1e-7, 4.0);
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
          if (use_imu_step && !imu_bias_ready) {
            P4_(3, 3) = warmup_bg_var;
          }
        } else {
          out.fault_flags |= MapFaultFlag::kPriorFusionSolveFailed;
          est_world = obs_world;
          P4_ = P4_pred;
        }
      } else {
        out.fault_flags |= MapFaultFlag::kPriorFusionSolveFailed;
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

  if (has_raw_imu_step && match_ok) {
    const double scan_dyaw = wrap_angle((sm_to_world * mr.pose).theta - prev_pose.theta);
    checkImuScaleAnomaly(
      scan_dyaw, step_imu_dyaw, step_imu_dt,
      eff_odom_delta, has_odom, mr.inlier_ratio, out.fault_flags);
  }

  current_pose_ = est_world;
  if (has_odom && online_calib_.config().enabled) {
    calib_odom_accum_ = calib_odom_accum_ * odom_delta;
    online_calib_.update(
      est_world, calib_odom_accum_, match_ok && !used_recovery,
      mr.score, mr.inlier_ratio);
  }
  out.pose = current_pose_;
  out.gyro_bias = gyro_bias_;

  // 2. 独立写图门控与关键帧门控：匹配失败、已知重叠不足或无IMU急转畸变风险帧仅输出位姿，禁止写图污染
  const bool rapid_turn_guard_trip =
    !use_imu_step &&
    (cfg_.rapid_rot_write_guard_rad > 0.0) &&
    (dth > cfg_.rapid_rot_write_guard_rad) &&
    (used_recovery || mr.inlier_ratio < cfg_.rapid_rot_min_inlier);
  const bool allow_map_write =
    match_ok &&
    (known_overlap >= cfg_.min_write_overlap_ratio) &&
    !rapid_turn_guard_trip;
  out.fault_flags |= compute_match_fault_flags(
    mr, known_overlap, match_ok, rapid_turn_guard_trip, allow_map_write, cfg_);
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
  odom_edge.information = buildOdomEdgeInformation(prev_kf_pose, match_cov, cfg_);
  graph_.addEdge(odom_edge);
  maybeAddImuPoseEdge(prev_kf_id, kf_id, odom_edge.measurement.theta);

  // 4. 更新全部活跃子图（双活跃交叠机制）
  const ScanDescriptor kf_desc = computeScanDescriptor(scan);
  for (auto & sm : active_submaps_) {
    const Pose2 sm_anchor_now = graph_.nodePose(sm.anchor_kf_id);
    const Pose2 pose_in_sm =
      sm.anchor_pose_at_creation * (sm_anchor_now.inverse() * current_pose_);
    sm.grid->insertScan(pose_in_sm, scan);
    if (!sm.member_kfs) {
      sm.member_kfs = std::make_shared<std::vector<SubmapMemberKf>>();
    }
    sm.member_kfs->push_back({kf_id, pose_in_sm});
    const int n_ins = sm.grid->numInserts();
    if (sm.descriptors.size() < 2u && n_ins >= cfg_.submap_num_scans / 2) {
      sm.descriptors.push_back(kf_desc);
    } else if (sm.descriptors.size() < 3u && n_ins >= cfg_.submap_num_scans) {
      sm.descriptors.push_back(kf_desc);
    }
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
    next_sm.descriptors.push_back(computeScanDescriptor(scan));
    next_sm.member_kfs = std::make_shared<std::vector<SubmapMemberKf>>();
    next_sm.member_kfs->push_back({kf_id, current_pose_});
    active_submaps_.push_back(std::move(next_sm));
  }

  // 当最老活跃子图满帧时冻结；异步模式下将耗时的 MapField 构建推迟至后台线程
  bool submap_just_frozen = false;
  if (active_submaps_.front().grid->numInserts() >= cfg_.submap_num_scans) {
    SubmapRecord done = std::move(active_submaps_.front());
    active_submaps_.pop_front();
    done.grid->compressOnFreeze();
    done.bev_descriptor = done.grid->computeBevDescriptor(done.grid->centerWorld());
    done.has_bev_descriptor = true;
    bev_index_.addSubmap(done.id, *done.grid);
    if (cfg_.use_intensity_loop && !cfg_.async_loop_closure) {
      intensity_loop_index_.addSubmap(done.id, *done.grid);
    }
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
    pruneStaleSubmapsIfNeeded();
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
    bool global_due = false;
    if (cfg_.enable_global_loop_fallback) {
      if (cfg_.global_loop_every_n_keyframes > 0) {
        if (last_global_trigger_kf_ < 0 ||
          (kf_id - last_global_trigger_kf_) >= cfg_.global_loop_every_n_keyframes)
        {
          global_due = true;
          last_global_trigger_kf_ = kf_id;
        }
      } else {
        global_due =
          (loop_check_counter_ % std::max(1, cfg_.global_loop_every_n_checks) == 0);
      }
      next_global_confirm_only_ = false;
      if (!global_due && !pending_global_loops_.empty()) {
        for (const auto & pg : pending_global_loops_) {
          if (kf_id > pg.to_id && (kf_id - pg.to_id) <= 6) {
            global_due = true;
            next_global_confirm_only_ = true;
            break;
          }
        }
      }
    }
    if (cfg_.async_loop_closure) {
      out.loop_check_due = true;
      out.global_loop_check_due = global_due;
    } else {
      last_loop_fault_flags_ = MapFaultFlag::kNone;
      new_loops = detectAndAddLoopClosures(kf_id, global_due);
      out.fault_flags |= last_loop_fault_flags_;
      if (new_loops > 0) {
        const PoseGraphStats pgo_stats = graph_.optimize(cfg_.graph_opt);
        if (!pgo_stats.converged) {
          out.fault_flags |= MapFaultFlag::kPoseGraphNotConverged;
        }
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
        if (sm.grid) {
          sm.grid->releaseCachedMapField();
        }
        break;
      }
    }
  }
}

void MapperCore::pruneStaleSubmapsIfNeeded()
{
  if (cfg_.max_finished_submaps <= 0 ||
    finished_submaps_.size() <= static_cast<std::size_t>(cfg_.max_finished_submaps))
  {
    return;
  }
  const double overlap_r = std::max(0.5, cfg_.lifelong_overlap_radius_m);
  while (finished_submaps_.size() > static_cast<std::size_t>(cfg_.max_finished_submaps)) {
    // 优先淘汰被较新子图高重叠覆盖的最老子图（Lifelong 环境更新），否则淘汰最老子图
    std::size_t victim = 0u;
    bool found_overlap = false;
    const std::size_t n = finished_submaps_.size();
    for (std::size_t i = 0; i + 4u < n && !found_overlap; ++i) {
      const Vec2 ci = submapWorldCenter(i);
      for (std::size_t j = n - 1u; j > i + 3u; --j) {
        const Vec2 cj = submapWorldCenter(j);
        if ((ci - cj).norm() <= overlap_r) {
          victim = i;
          found_overlap = true;
          break;
        }
      }
    }
    const int victim_id = finished_submaps_[victim].id;
    bev_index_.removeSubmap(victim_id);
    intensity_loop_index_.removeSubmap(victim_id);
    finished_submaps_.erase(finished_submaps_.begin() + static_cast<std::ptrdiff_t>(victim));
    field_lru_order_.erase(
      std::remove(field_lru_order_.begin(), field_lru_order_.end(), victim_id),
      field_lru_order_.end());
    ++pruned_submaps_;
  }
  rebuildSubmapSpatialHash();
  ++map_version_;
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
  const ScanDescriptor query_desc = computeScanDescriptor(out.scan);
  ScanDescriptor query_bev_desc{};
  bool has_query_bev = false;
  std::unordered_map<int, BevMatchResult> bev_hints;
  std::unordered_map<int, IntensityLoopMatch> intensity_hints;
  Pose2 q_in_active_sm{};
  if (!active_submaps_.empty() && active_submaps_.front().grid &&
    active_submaps_.front().grid->numInserts() >= 8)
  {
    const auto & psm = active_submaps_.front();
    const Pose2 psm_anchor_now = graph_.nodePose(psm.anchor_kf_id);
    q_in_active_sm = psm.anchor_pose_at_creation * (psm_anchor_now.inverse() * cur_pose);
    query_bev_desc = psm.grid->computeBevDescriptor(q_in_active_sm.trans());
    has_query_bev = true;
    if (allow_global_fallback && cfg_.enable_global_loop_fallback &&
      bev_index_.numIndexedSubmaps() > 0u)
    {
      const int max_cand_sm_id = psm.id - std::max(1, cfg_.loop_min_submap_gap);
      if (max_cand_sm_id >= 0) {
        const auto q_kps = bev_index_.extract(*psm.grid, psm.id);
        for (const auto & hm : bev_index_.query(q_kps, max_cand_sm_id, 3)) {
          bev_hints[hm.submap_id] = hm;
        }
      }
    }
    if (cfg_.use_intensity_loop && allow_global_fallback &&
      cfg_.enable_global_loop_fallback &&
      intensity_loop_index_.numIndexedSubmaps() > 0u)
    {
      const int max_cand_sm_id = psm.id - std::max(1, cfg_.loop_min_submap_gap);
      if (max_cand_sm_id >= 0) {
        const auto q_int_feats = IntensityLoopIndex::extract(
          psm.id, *psm.grid, cfg_.intensity_loop);
        for (const auto & im : intensity_loop_index_.query(
            q_int_feats, max_cand_sm_id, cfg_.intensity_loop.max_candidates))
        {
          intensity_hints[im.submap_id] = im;
        }
      }
    }
  }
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
  out.global_confirm_only = next_global_confirm_only_;
  out.global_beams_subsample = cfg_.global_loop_beams_subsample;
  out.global_max_time_ms = cfg_.global_loop_max_time_ms;
  out.global_min_score = cfg_.global_loop_min_score;
  out.global_min_inlier_ratio = cfg_.global_loop_min_inlier_ratio;
  out.global_min_visibility = cfg_.global_loop_min_visibility;
  out.global_min_peak_margin = cfg_.global_loop_min_peak_margin;
  out.global_max_candidates = cfg_.global_loop_max_candidates;
  out.global_min_submap_sep = cfg_.global_loop_min_submap_sep;
  out.global_min_descriptor_sim = cfg_.global_loop_min_descriptor_sim;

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
    const bool has_field = (sm.field && sm.field->valid());
    if (!has_field && (!sm.grid || sm.grid->empty())) {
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
    snap.member_kfs = sm.member_kfs;
    snap.prior_in_sm = sm.anchor_pose_at_creation * (sm_anchor_opt.inverse() * cur_pose);
    snap.local_window_eligible = local_ok;
    snap.dist_to_prior = dist;
    snap.submap_gap = cur_sm_id - sm.id;
    double best_dsim = 0.0;
    for (const auto & sd : sm.descriptors) {
      best_dsim = std::max(best_dsim, descriptorCosineSim(query_desc, sd));
    }
    if (has_query_bev && sm.has_bev_descriptor) {
      best_dsim = std::max(best_dsim, descriptorCosineSim(query_bev_desc, sm.bev_descriptor));
    }
    snap.descriptor_sim = best_dsim;
    for (const auto & pg : pending_global_loops_) {
      if (((pg.submap_id >= 0 && pg.submap_id == sm.id) || pg.from_id == sm.anchor_kf_id) &&
        std::abs(kf_id - pg.to_id) <= 25) {
        snap.pending_global_confirm = true;
        break;
      }
    }
    auto bh_it = bev_hints.find(sm.id);
    if (bh_it != bev_hints.end()) {
      snap.has_bev_pose_hint = true;
      snap.bev_pose_hint_in_sm = bh_it->second.T_cand_from_query * q_in_active_sm;
      snap.bev_inlier_count = bh_it->second.inliers;
    }
    auto ih_it = intensity_hints.find(sm.id);
    if (ih_it != intensity_hints.end()) {
      snap.has_intensity_pose_hint = true;
      snap.intensity_pose_hint_in_sm = ih_it->second.T_target_query * q_in_active_sm;
      snap.intensity_inlier_count = ih_it->second.inlier_count;
      if (ih_it->second.has_competing_hint) {
        snap.has_intensity_competing_hint = true;
        snap.intensity_competing_hint_in_sm =
          ih_it->second.competing_T_target_query * q_in_active_sm;
      }
    }
    snap.field = sm.field;
    scored.push_back({dist, std::move(snap)});
  }

  std::sort(
    scored.begin(), scored.end(),
    [](const DistCand & a, const DistCand & b) {return a.dist < b.dist;});

  out.candidates.reserve(scored.size());
  std::size_t reload_local = 0;
  std::size_t reload_global = 0;
  for (auto & item : scored) {
    if (!item.snap.field || !item.snap.field->valid()) {
      const bool is_loc = item.snap.local_window_eligible;
      if ((is_loc && reload_local >= 2u) || (!is_loc && reload_global >= 2u)) {
        continue;
      }
      for (const auto & sm : finished_submaps_) {
        if (sm.id == item.snap.submap_id && sm.grid && !sm.grid->empty()) {
          out.pending_submap_builds.push_back(
            {sm.id, cfg_.map_field_sigma, cfg_.loop_map_resolution_m, sm.grid});
          if (is_loc) {
            ++reload_local;
          } else {
            ++reload_global;
          }
          break;
        }
      }
    }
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
      out.push_back({
        sm.id, cfg_.map_field_sigma, cfg_.loop_map_resolution_m, sm.grid,
        cfg_.use_intensity_loop, cfg_.intensity_loop});
    }
  }
  return out;
}

bool MapperCore::verifyGlobalLoopConsistency(const PoseEdge2D & edge, int submap_id)
{
  // 全局闭环兜底要求至少两条近邻关键帧闭环成对几何一致
  // （拦截对称走廊单帧 180° 假闭环）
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
  if (confirmed) {
    pending_global_loops_.erase(
      std::remove_if(
        pending_global_loops_.begin(), pending_global_loops_.end(),
        [&](const PendingGlobalLoop & p) {
          return (submap_id >= 0 && p.submap_id == submap_id) || p.from_id == edge.from_id;
        }),
      pending_global_loops_.end());
    return true;
  }
  pending_global_loops_.push_back({submap_id, edge.from_id, edge.to_id, edge.measurement});
  while (pending_global_loops_.size() > 12u) {
    pending_global_loops_.pop_front();
  }
  return confirmed;
}

bool MapperCore::verifyLocalLoopConsistency(
  const PoseEdge2D & edge,
  int submap_id,
  std::vector<PoseEdge2D> & out_confirmed_edges)
{
  out_confirmed_edges.clear();
  if (!cfg_.require_local_loop_consistency) {
    out_confirmed_edges.push_back(edge);
    return true;
  }

  const Pose2 cur_from = graph_.nodePose(edge.from_id);
  const Pose2 cur_to = graph_.nodePose(edge.to_id);
  const Pose2 corr_new = (cur_from * edge.measurement) * cur_to.inverse();
  const int win = std::max(5, cfg_.local_loop_pcm_kf_window);

  // 1) 若邻域内已有已确认的局部/全局回环边，要求新回环与之几何一致，否则直接拦截错边
  bool has_accepted_neighbor = false;
  bool agrees_with_accepted = false;
  for (const auto & e : graph_.edges()) {
    if (!e.is_loop_closure) {
      continue;
    }
    if (std::abs(e.to_id - edge.to_id) <= win &&
      std::abs(e.from_id - edge.from_id) <= win * 2)
    {
      has_accepted_neighbor = true;
      const Pose2 pf = graph_.nodePose(e.from_id);
      const Pose2 pt = graph_.nodePose(e.to_id);
      const Pose2 corr_acc = (pf * e.measurement) * pt.inverse();
      const Pose2 diff = corr_acc.inverse() * corr_new;
      if (std::hypot(diff.x, diff.y) <= cfg_.local_loop_pcm_trans_m &&
        std::abs(wrap_angle(diff.theta)) <= cfg_.local_loop_pcm_rot_rad)
      {
        agrees_with_accepted = true;
        break;
      }
    }
  }
  if (has_accepted_neighbor) {
    if (agrees_with_accepted) {
      PoseEdge2D confirmed = edge;
      confirmed.multi_frame_confirmed = true;
      out_confirmed_edges.push_back(std::move(confirmed));
      return true;
    }
    return false;
  }

  // 2) 邻域尚无已入图回环：在挂起队列中寻找另一条不同关键帧的成对一致边，双确认后一起放行
  int matched_idx = -1;
  for (int idx = static_cast<int>(pending_local_loops_.size()) - 1; idx >= 0; --idx) {
    const auto & prev = pending_local_loops_[static_cast<std::size_t>(idx)];
    if (prev.edge.to_id == edge.to_id) {
      continue;
    }
    if (std::abs(edge.to_id - prev.edge.to_id) > win ||
      std::abs(edge.from_id - prev.edge.from_id) > win * 2)
    {
      continue;
    }
    const Pose2 pf = graph_.nodePose(prev.edge.from_id);
    const Pose2 pt = graph_.nodePose(prev.edge.to_id);
    const Pose2 corr_prev = (pf * prev.edge.measurement) * pt.inverse();
    const Pose2 diff = corr_prev.inverse() * corr_new;
    if (std::hypot(diff.x, diff.y) <= cfg_.local_loop_pcm_trans_m &&
      std::abs(wrap_angle(diff.theta)) <= cfg_.local_loop_pcm_rot_rad)
    {
      matched_idx = idx;
      break;
    }
  }

  if (matched_idx >= 0) {
    PoseEdge2D prev_edge =
      pending_local_loops_[static_cast<std::size_t>(matched_idx)].edge;
    prev_edge.multi_frame_confirmed = true;
    out_confirmed_edges.push_back(prev_edge);

    PoseEdge2D cur_edge = edge;
    cur_edge.multi_frame_confirmed = true;
    out_confirmed_edges.push_back(cur_edge);

    pending_local_loops_.erase(pending_local_loops_.begin() + matched_idx);
    return true;
  }

  pending_local_loops_.push_back(
    PendingLocalLoop{submap_id, edge});
  if (pending_local_loops_.size() > 24u) {
    pending_local_loops_.pop_front();
  }
  return false;
}

int MapperCore::applyAsyncLoopResults(const std::vector<LoopWorkerResult> & results)
{
  last_async_loop_fault_flags_ = MapFaultFlag::kNone;
  // 1. 回挂后台已构建完成的子图 MapField
  for (const auto & r : results) {
    intensity_diag_.loop_hints_evaluated +=
      static_cast<std::uint64_t>(std::max(0, r.intensity_hints_evaluated));
    intensity_diag_.loop_hints_blocked_by_obs +=
      static_cast<std::uint64_t>(std::max(0, r.intensity_hints_blocked_by_obs));
    if (r.intensity_hints_blocked_by_obs > 0) {
      last_async_loop_fault_flags_ |= MapFaultFlag::kIntensityLoopBlockedByObs;
    }
    if (r.found && r.used_intensity_pose_hint) {
      ++intensity_diag_.loop_hints_accepted;
    }
    intensity_diag_.loop_retrieval_total_ms += r.intensity_retrieval_ms;
    for (const auto & feat : r.built_intensity_features) {
      intensity_loop_index_.addFeatures(feat);
    }
    for (const auto & bf : r.built_fields) {
      if (!bf.second || !bf.second->valid()) {
        continue;
      }
      for (auto & sm : finished_submaps_) {
        if (sm.id == bf.first) {
          sm.field = bf.second;
          field_lru_order_.erase(
            std::remove(field_lru_order_.begin(), field_lru_order_.end(), sm.id),
            field_lru_order_.end());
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
      std::vector<PoseEdge2D> edges_to_add;
      if (r.used_global_fallback) {
        if (!verifyGlobalLoopConsistency(e, r.matched_submap_id)) {
          last_async_loop_fault_flags_ |= MapFaultFlag::kGlobalLoopConsistencyRejected;
          continue;
        }
        PoseEdge2D confirmed = e;
        confirmed.multi_frame_confirmed = true;
        edges_to_add.push_back(std::move(confirmed));
      } else {
        if (!verifyLocalLoopConsistency(e, r.matched_submap_id, edges_to_add)) {
          last_async_loop_fault_flags_ |= MapFaultFlag::kLocalLoopPcmRejected;
          continue;
        }
      }
      for (const auto & ea : edges_to_add) {
        graph_.addEdge(ea);
        ++added;
      }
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
    const PoseGraphStats pgo_stats = optimizeGraph();
    if (!pgo_stats.converged) {
      last_async_loop_fault_flags_ |= MapFaultFlag::kPoseGraphNotConverged;
    }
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
  intensity_diag_.loop_hints_evaluated +=
    static_cast<std::uint64_t>(std::max(0, res.intensity_hints_evaluated));
  intensity_diag_.loop_hints_blocked_by_obs +=
    static_cast<std::uint64_t>(std::max(0, res.intensity_hints_blocked_by_obs));
  if (res.intensity_hints_blocked_by_obs > 0) {
    last_loop_fault_flags_ |= MapFaultFlag::kIntensityLoopBlockedByObs;
  }
  if (res.found && res.used_intensity_pose_hint) {
    ++intensity_diag_.loop_hints_accepted;
  }
  intensity_diag_.loop_retrieval_total_ms += res.intensity_retrieval_ms;
  for (const auto & feat : res.built_intensity_features) {
    intensity_loop_index_.addFeatures(feat);
  }
  for (const auto & bf : res.built_fields) {
    if (!bf.second || !bf.second->valid()) {
      continue;
    }
    for (auto & sm : finished_submaps_) {
      if (sm.id == bf.first) {
        sm.field = bf.second;
        field_lru_order_.erase(
          std::remove(field_lru_order_.begin(), field_lru_order_.end(), sm.id),
          field_lru_order_.end());
        field_lru_order_.push_back(sm.id);
        enforceLoopFieldLru(sm.id);
        break;
      }
    }
  }
  if (!res.found) {
    return 0;
  }
  std::vector<PoseEdge2D> edges_to_add;
  if (res.used_global_fallback) {
    if (!verifyGlobalLoopConsistency(res.edge, res.matched_submap_id)) {
      last_loop_fault_flags_ |= MapFaultFlag::kGlobalLoopConsistencyRejected;
      return 0;
    }
    PoseEdge2D confirmed = res.edge;
    confirmed.multi_frame_confirmed = true;
    edges_to_add.push_back(std::move(confirmed));
  } else {
    if (!verifyLocalLoopConsistency(res.edge, res.matched_submap_id, edges_to_add)) {
      last_loop_fault_flags_ |= MapFaultFlag::kLocalLoopPcmRejected;
      return 0;
    }
  }
  int added = 0;
  for (const auto & ea : edges_to_add) {
    graph_.addEdge(ea);
    ++added;
  }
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
  online_calib_.break_continuity();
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

  // 按行条带流式累加 Log-Odds，避免高分辨率大图一次性分配 W*H*(4+2) 字节瞬时内存峰值
  constexpr int kStripRows = 128;
  const int strip_h_max = std::min(H, kStripRows);
  const std::size_t strip_cap =
    static_cast<std::size_t>(W) * static_cast<std::size_t>(strip_h_max);
  std::vector<float> sum_lo(strip_cap, 0.0f);
  std::vector<float> sum_w(strip_cap, 0.0f);

  for (int strip_y0 = 0; strip_y0 < H; strip_y0 += kStripRows) {
    const int strip_y1 = std::min(H - 1, strip_y0 + kStripRows - 1);
    const std::size_t strip_cells =
      static_cast<std::size_t>(strip_y1 - strip_y0 + 1) * static_cast<std::size_t>(W);
    std::fill_n(sum_lo.begin(), strip_cells, 0.0f);
    std::fill_n(sum_w.begin(), strip_cells, 0.0f);

    for (const auto & it : items) {
      const int gy0 = std::max(strip_y0, static_cast<int>(std::floor((it.min_wy - oy) * inv_res)));
      const int gy1 = std::min(strip_y1, static_cast<int>(std::ceil((it.max_wy - oy) * inv_res)));
      if (gy0 > gy1) {
        continue;
      }
      const int gx0 = std::max(0, static_cast<int>(std::floor((it.min_wx - ox) * inv_res)));
      const int gx1 = std::min(W - 1, static_cast<int>(std::ceil((it.max_wx - ox) * inv_res)));

      const double c = std::cos(it.w2sm.theta);
      const double sn = std::sin(it.w2sm.theta);
      const double step_sx = c * res * it.s_inv_res;
      const double step_sy = sn * res * it.s_inv_res;

      for (int gy = gy0; gy <= gy1; ++gy) {
        const double wy = oy + (static_cast<double>(gy) + 0.5) * res;
        const double wx0 = ox + (static_cast<double>(gx0) + 0.5) * res;
        double sx_f = (it.w2sm.x + c * wx0 - sn * wy - it.s_ox) * it.s_inv_res;
        double sy_f = (it.w2sm.y + sn * wx0 + c * wy - it.s_oy) * it.s_inv_res;
        const std::size_t local_row =
          static_cast<std::size_t>(gy - strip_y0) * static_cast<std::size_t>(W);
        for (int gx = gx0; gx <= gx1; ++gx) {
          const int sx = static_cast<int>(std::floor(sx_f));
          const int sy = static_cast<int>(std::floor(sy_f));
          if (static_cast<unsigned>(sx) < static_cast<unsigned>(it.sw) &&
            static_cast<unsigned>(sy) < static_cast<unsigned>(it.sh))
          {
            const std::uint8_t v =
              it.p8[static_cast<std::size_t>(sy) * static_cast<std::size_t>(it.sw) + sx];
            if (v != 255u) {
              const std::size_t local_idx = local_row + static_cast<std::size_t>(gx);
              const float lo_v = u8_to_lo[v];
              // 适度提高已确认占据子图的融合权重，防止早期远距/漂移白区子图把后发现的墙体稀释为自由区
              const float w_v = (lo_v >= lo_occ) ? 1.5f : 1.0f;
              sum_lo[local_idx] += lo_v * w_v;
              sum_w[local_idx] += w_v;
            }
          }
          sx_f += step_sx;
          sy_f += step_sy;
        }
      }
    }

    const std::size_t global_offset =
      static_cast<std::size_t>(strip_y0) * static_cast<std::size_t>(W);
    for (std::size_t i = 0; i < strip_cells; ++i) {
      if (sum_w[i] <= 0.0f) {
        continue;
      }
      const float avg_lo = sum_lo[i] / sum_w[i];
      if (avg_lo >= lo_occ) {
        grid.cells[global_offset + i] = 100;
      } else if (avg_lo <= lo_free) {
        grid.cells[global_offset + i] = 0;
      }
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
    SubmapConfig reproj_cfg = cfg_.submap;
    reproj_cfg.enable_dynamic_filter = false;
    reproj_cfg.dedup_log_odds_per_scan = true;
    if (reproj_cfg.max_free_ray_range <= 0.0 && cfg_.reproj_max_free_ray_range > 0.0) {
      reproj_cfg.max_free_ray_range = cfg_.reproj_max_free_ray_range;
    }
    if (cfg_.reproj_max_hit_range > 0.0) {
      reproj_cfg.max_ray_range = std::min(reproj_cfg.max_ray_range, cfg_.reproj_max_hit_range);
    }
    reproj_cfg.hit_prob = std::max(reproj_cfg.hit_prob, 0.68);
    reproj_cfg.miss_prob = std::max(reproj_cfg.miss_prob, 0.42);
    reproj_cfg.occ_thresh = std::max(reproj_cfg.occ_thresh, 0.60);
    if (keyframes_.size() >= 10u && cfg_.reproj_min_occ_hits > 1) {
      reproj_cfg.min_occ_hits = std::max(reproj_cfg.min_occ_hits, cfg_.reproj_min_occ_hits);
    }
    ScanFilterConfig reproj_filter;
    reproj_filter.max_grazing_angle_deg = cfg_.reproj_grazing_angle_deg;
    const bool use_grazing = (cfg_.reproj_grazing_angle_deg > 10.0 &&
      cfg_.reproj_grazing_angle_deg < 89.5);
    SubmapGrid global_grid(-1, Pose2{}, reproj_cfg);
    for (const auto & kf : keyframes_) {
      const Scan filtered = (use_grazing && kf.scan.points.size() >= 32u) ?
        filter_scan(kf.scan, reproj_filter) : kf.scan;
      global_grid.insertScan(graph_.nodePose(kf.id), filtered);
    }
    return global_grid.toOccupancyGrid();
  }
  return buildGlobalMapFromSnapshot(captureGlobalMapSnapshot());
}

double MapperCore::alignToDominantWallAxis()
{
  if (keyframes_.empty() || graph_.numNodes() == 0u) {
    return 0.0;
  }
  constexpr int kBins = 180;
  constexpr double kHalfPi = 0.5 * kPi;
  constexpr double kQuarterPi = 0.25 * kPi;
  std::array<double, kBins> hist{};
  hist.fill(0.0);
  int total_chords = 0;
  const std::size_t kf_step = std::max<std::size_t>(1u, keyframes_.size() / 200u);
  for (std::size_t ki = 0; ki < keyframes_.size(); ki += kf_step) {
    const auto & kf = keyframes_[ki];
    const std::size_t n = kf.scan.points.size();
    if (n < 16u) {
      continue;
    }
    const Pose2 p = graph_.nodePose(kf.id);
    const double c = std::cos(p.theta);
    const double s = std::sin(p.theta);
    const std::size_t stride = std::max<std::size_t>(1u, n / 180u);
    for (std::size_t i = 0; i + stride < n; i += stride) {
      const Vec2 & a = kf.scan.points[i];
      const Vec2 & b = kf.scan.points[i + stride];
      const double dxb = b.x() - a.x();
      const double dyb = b.y() - a.y();
      const double len = std::hypot(dxb, dyb);
      if (len < 0.10 || len > 0.80) {
        continue;
      }
      const double wx = c * dxb - s * dyb;
      const double wy = s * dxb + c * dyb;
      double ang = std::atan2(wy, wx);
      ang = std::fmod(ang + 2.0 * kPi, kHalfPi);
      if (ang >= kQuarterPi) {
        ang -= kHalfPi;
      }
      int bin = static_cast<int>(std::floor((ang + kQuarterPi) / kHalfPi * kBins));
      bin = std::clamp(bin, 0, kBins - 1);
      hist[static_cast<std::size_t>(bin)] += len;
      ++total_chords;
    }
  }
  if (total_chords < 64) {
    return 0.0;
  }
  std::array<double, kBins> smooth{};
  double sum = 0.0;
  int best_bin = 0;
  double best_val = -1.0;
  for (int i = 0; i < kBins; ++i) {
    const auto at = [&](int idx) {
        return hist[static_cast<std::size_t>((idx + kBins) % kBins)];
      };
    const double v = (at(i - 2) + 4.0 * at(i - 1) + 6.0 * at(i) +
      4.0 * at(i + 1) + at(i + 2)) / 16.0;
    smooth[static_cast<std::size_t>(i)] = v;
    sum += v;
    if (v > best_val) {
      best_val = v;
      best_bin = i;
    }
  }
  const double mean_val = sum / static_cast<double>(kBins);
  if (mean_val <= 1e-9 || (best_val / mean_val) < 2.0) {
    return 0.0;
  }
  const double y0 = smooth[static_cast<std::size_t>((best_bin - 1 + kBins) % kBins)];
  const double y1 = smooth[static_cast<std::size_t>(best_bin)];
  const double y2 = smooth[static_cast<std::size_t>((best_bin + 1) % kBins)];
  const double denom = (y0 - 2.0 * y1 + y2);
  const double delta = (std::abs(denom) > 1e-9) ?
    std::clamp(0.5 * (y0 - y2) / denom, -0.5, 0.5) : 0.0;
  const double dom_ang = ((static_cast<double>(best_bin) + 0.5 + delta) /
    static_cast<double>(kBins)) * kHalfPi - kQuarterPi;
  const double rot_rad = -dom_ang;
  if (std::abs(rot_rad) < 0.0035) {
    return 0.0;
  }
  const Pose2 rot(0.0, 0.0, rot_rad);
  for (std::size_t i = 0; i < graph_.numNodes(); ++i) {
    const int nid = static_cast<int>(i);
    graph_.setNodePose(nid, rot * graph_.nodePose(nid));
  }
  current_pose_ = rot * current_pose_;
  last_kf_pose_ = rot * last_kf_pose_;
  ++map_version_;
  return rot_rad;
}

bool MapperCore::saveMapYaml(const std::string & base_path, std::string & err)
{
  optimizeGraph();
  if (cfg_.enable_map_auto_align) {
    (void)alignToDominantWallAxis();
  }
  const OccupancyGrid grid = buildGlobalMap(cfg_.final_map_reproject);
  if (grid.width <= 0 || grid.height <= 0) {
    err = "MapperCore::saveMapYaml: empty global map";
    return false;
  }
  return save_map_yaml(grid, base_path, err);
}


OccupancyGrid MapperCore::buildRoiPatchMap(
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, double margin_m) const
{
  const ScopedThreadName scoped_name("smap_patch");
  if (keyframes_.empty() || !std::isfinite(min_x) || !std::isfinite(max_x) ||
    !std::isfinite(min_y) || !std::isfinite(max_y) ||
    max_x <= min_x || max_y <= min_y)
  {
    return OccupancyGrid{};
  }
  const double res = std::clamp(resolution_m, 0.01, 0.10);
  const double margin = std::max(0.0, margin_m);
  const double roi_x0 = min_x - margin;
  const double roi_x1 = max_x + margin;
  const double roi_y0 = min_y - margin;
  const double roi_y1 = max_y + margin;

  SubmapConfig pcfg = cfg_.submap;
  pcfg.resolution = res;
  pcfg.use_tsdf_matching = false;
  pcfg.use_intensity_layer = false;
  const double reach = std::max(2.0, std::min(pcfg.max_ray_range, 16.0));
  SubmapGrid fine_sm(-2, Pose2{}, pcfg);
  int inserted = 0;
  for (const auto & kf : keyframes_) {
    const Pose2 p = graph_.nodePose(kf.id);
    if (p.x < roi_x0 - reach || p.x > roi_x1 + reach ||
      p.y < roi_y0 - reach || p.y > roi_y1 + reach)
    {
      continue;
    }
    fine_sm.insertScan(p, kf.scan);
    ++inserted;
  }
  if (inserted == 0 || fine_sm.empty()) {
    return OccupancyGrid{};
  }

  const OccupancyGrid full = fine_sm.toOccupancyGrid();
  if (full.width <= 0 || full.height <= 0) {
    return OccupancyGrid{};
  }
  const int ix0 = std::clamp(
    static_cast<int>(std::floor((roi_x0 - full.origin_x) / full.resolution)), 0, full.width - 1);
  const int ix1 = std::clamp(
    static_cast<int>(std::ceil((roi_x1 - full.origin_x) / full.resolution)), ix0 + 1, full.width);
  const int iy0 = std::clamp(
    static_cast<int>(std::floor((roi_y0 - full.origin_y) / full.resolution)), 0, full.height - 1);
  const int iy1 = std::clamp(
    static_cast<int>(std::ceil((roi_y1 - full.origin_y) / full.resolution)), iy0 + 1, full.height);

  OccupancyGrid patch;
  patch.resolution = full.resolution;
  patch.width = ix1 - ix0;
  patch.height = iy1 - iy0;
  patch.origin_x = full.origin_x + static_cast<double>(ix0) * full.resolution;
  patch.origin_y = full.origin_y + static_cast<double>(iy0) * full.resolution;
  patch.cells.assign(
    static_cast<std::size_t>(patch.width) * static_cast<std::size_t>(patch.height), -1);
  for (int y = 0; y < patch.height; ++y) {
    const int sy = iy0 + y;
    for (int x = 0; x < patch.width; ++x) {
      const int sx = ix0 + x;
      patch.cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(patch.width) +
        static_cast<std::size_t>(x)] =
        full.cells[static_cast<std::size_t>(sy) * static_cast<std::size_t>(full.width) +
        static_cast<std::size_t>(sx)];
    }
  }
  return patch;
}

bool MapperCore::saveRoiPatchMapYaml(
  const std::string & base_path,
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, std::string & err, double margin_m)
{
  optimizeGraph();
  const OccupancyGrid patch = buildRoiPatchMap(
    min_x, max_x, min_y, max_y, resolution_m, margin_m);
  if (patch.width <= 0 || patch.height <= 0) {
    err = "MapperCore::saveRoiPatchMapYaml: empty ROI patch map";
    return false;
  }
  return save_map_yaml(patch, base_path, err);
}

}  // namespace sloc
