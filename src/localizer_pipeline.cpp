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

#include "scan_localizer/localizer_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <utility>

#include "scan_localizer/logging.hpp"

namespace sloc
{

namespace
{

std::shared_ptr<Matcher> make_pipeline_matcher(
  const std::string & name, const OccupancyGrid & grid, double ndt_voxel)
{
  if (name == "field_gn") {
    return std::make_shared<FieldGnMatcher>();
  }
  if (name == "correlative") {
    return std::make_shared<CorrelativeMatcher>();
  }
  if (name == "icp_p2p") {
    return std::make_shared<IcpP2pMatcher>();
  }
  if (name == "ndt") {
    auto m = std::make_shared<NdtMatcher>();
    if (m->build(grid, ndt_voxel)) {return m;}
  }
  return std::make_shared<ComposedMatcher>(
    std::make_shared<CorrelativeMatcher>(),
    std::make_shared<FieldGnMatcher>());
}

}  // namespace

LocalizerPipeline::LocalizerPipeline(PipelineConfig cfg)
: cfg_(std::move(cfg))
{
  effective_filter_cfg_ = cfg_.filter;
  core_ = std::make_unique<LocalizerCore>(cfg_.core);
  core_->set_global_multi_fn(
    [this](const Scan & s) {
      if (cfg_.use_global_search) {
        return run_global_locked(s, active_scan_stamp_s_);
      }
      return GlobalResult{};
    });
  if (cfg_.use_global_search && cfg_.global_async) {
    global_worker_ = std::make_unique<AsyncGlobalWorker>(cfg_.global_worker);
  }
  if (cfg_.blackbox.enabled) {
    blackbox_ = std::make_shared<BlackboxRecorder>(cfg_.blackbox);
  }
}

LocalizerPipeline::~LocalizerPipeline()
{
  global_worker_.reset();
  blackbox_.reset();
}

bool LocalizerPipeline::load_map(
  const OccupancyGrid & grid, bool keep_pose,
  const std::string & zones_json_path)
{
  const int pool_levels = cfg_.use_global_search ?
    std::clamp(cfg_.map_max_pool_levels, 1, 16) : 1;
  auto field = std::make_shared<MapField>();
  if (!field->build(
      grid, cfg_.likelihood_sigma, 65, 25, pool_levels, true,
      cfg_.map_max_memory_mb))
  {
    return false;
  }
  auto matcher = make_pipeline_matcher(cfg_.matcher_name, grid, cfg_.ndt_voxel);

  std::shared_ptr<SemanticZoneMap> loaded_zones;
  if (!zones_json_path.empty()) {
    auto zm = std::make_shared<SemanticZoneMap>();
    std::string zerr;
    if (load_semantic_zones_file(zones_json_path, *zm, &zerr)) {
      const auto hm = zm->validate_against(
        *field, cfg_.semantic_zones_strict_hash);
      if (hm == ZoneHashMatch::kExactHash || hm == ZoneHashMatch::kUnchecked ||
        hm == ZoneHashMatch::kMetaOnly)
      {
        loaded_zones = std::move(zm);
      }
    }
  }

  std::lock_guard<std::mutex> lk(state_mtx_);
  const bool first = (field_ == nullptr);
  field_ = std::move(field);
  matcher_ = std::move(matcher);
  if (global_worker_) {global_worker_->invalidate();}
  retry_gate_.reset();
  core_->set_map(field_);
  core_->set_matcher(matcher_);
  zone_map_ = std::move(loaded_zones);
  active_zone_mask_.clear();
  active_zones_str_.clear();
  last_zone_eval_state_ = core_->state();
  last_zone_manual_global_ = core_->is_manual_global();
  sync_effective_config_locked();
  if (blackbox_) {
    blackbox_->set_map_hash(field_->map_hash());
    blackbox_->set_active_zones("");
  }
  if (first && !cfg_.pose_persist_path.empty() &&
    core_->state() == LocState::UNINIT)
  {
    PersistedPose saved;
    if (load_persisted_pose(cfg_.pose_persist_path, field_->map_hash(), saved)) {
      core_->add_hypotheses({saved.pose});
    }
  }
  if (!first && !keep_pose) {
    core_->request_global(true);
  }
  return true;
}

bool LocalizerPipeline::load_map_yaml(
  const std::string & yaml_path, bool keep_pose,
  const std::string & zones_json_path)
{
  OccupancyGrid grid;
  std::string err;
  if (!sloc::load_map_yaml(yaml_path, grid, err)) {
    return false;
  }
  std::string eff_zones = zones_json_path;
  if (eff_zones.empty()) {
    namespace fs = std::filesystem;
    fs::path zp(yaml_path);
    zp.replace_extension(".zones.json");
    std::error_code ec;
    if (fs::exists(zp, ec) && !ec) {
      eff_zones = zp.string();
    }
  }
  return load_map(grid, keep_pose, eff_zones);
}

void LocalizerPipeline::set_initial_pose(const Pose2 & pose)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (global_worker_) {global_worker_->invalidate();}
  retry_gate_.reset();
  core_->set_initial_pose(pose);
}

bool LocalizerPipeline::request_global(bool manual)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (global_worker_) {global_worker_->invalidate();}
  retry_gate_.reset();
  return core_->request_global(manual);
}

void LocalizerPipeline::push_odom(
  double stamp_s, const Pose2 & odom_pose,
  double vx, double vy, double wz)
{
  double iy = 0.0;
  bool ist = false;
  std::shared_ptr<BlackboxRecorder> bb;
  {
    std::lock_guard<std::mutex> slk(sensor_mtx_);
    odom_sync_.push(stamp_s, odom_pose, vx, vy, wz);
    iy = imu_yaw_;
    ist = imu_started_;
    bb = blackbox_;
  }
  if (bb) {
    bb->record_odom(stamp_s, odom_pose, iy, ist);
  }
}

void LocalizerPipeline::push_imu_gyro(double stamp_s, double wz, double max_dt_s)
{
  if (!std::isfinite(stamp_s) || !std::isfinite(wz)) {return;}
  std::lock_guard<std::mutex> slk(sensor_mtx_);
  if (!imu_started_) {
    imu_started_ = true;
    last_imu_stamp_s_ = stamp_s;
    last_imu_wz_ = wz;
    return;
  }
  const double dt = stamp_s - last_imu_stamp_s_;
  if (dt <= 0.0 || (max_dt_s > 0.0 && dt > max_dt_s)) {
    last_imu_stamp_s_ = stamp_s;
    last_imu_wz_ = wz;
    return;
  }
  const double prev_wz = last_imu_wz_;
  last_imu_stamp_s_ = stamp_s;
  last_imu_wz_ = wz;
  imu_yaw_ += 0.5 * (prev_wz + wz) * dt;
  pending_imu_dt_ += dt;
  has_pending_imu_ = true;
}

CoreOutput LocalizerPipeline::process_scan(
  double stamp_s, const Scan & scan,
  const std::vector<double> & rel_times_s)
{
  Scan active_scan = scan;
  if (rel_times_s.size() == scan.points.size() && !rel_times_s.empty()) {
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    {
      std::lock_guard<std::mutex> slk(sensor_mtx_);
      odom_sync_.estimate_twist(stamp_s, vx, vy, wz);
    }
    active_scan = deskew_scan(active_scan, rel_times_s, vx, vy, wz);
  }

  Pose2 odom_at_scan{};
  bool odom_stale = false;
  double stale_age_s = 0.0;
  bool have_odom = false;
  {
    std::lock_guard<std::mutex> slk(sensor_mtx_);
    have_odom = odom_sync_.lookup(
      stamp_s, odom_at_scan, cfg_.odom_timeout_s, odom_stale, stale_age_s);
  }

  CoreOutput out;
  bool should_persist = false;
  std::string persist_hash;
  Pose2 persist_pose{};
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!field_) {return out;}
    active_scan_stamp_s_ = stamp_s;
    if (have_odom) {
      core_->on_odom(odom_at_scan);
    }
    {
      std::lock_guard<std::mutex> slk(sensor_mtx_);
      if (has_pending_imu_) {
        core_->on_imu_yaw(imu_yaw_, pending_imu_dt_);
        pending_imu_dt_ = 0.0;
        has_pending_imu_ = false;
      }
    }
    if (zone_map_) {
      const Pose2 pose_pred = have_odom ?
        (core_->map_to_odom() * odom_at_scan) : core_->pose();
      const LocState cur_state = core_->state();
      const bool cur_manual = core_->is_manual_global();
      const auto cov = core_->last_cov();
      const double pos_sigma = std::sqrt(
        std::max(0.0, std::max(cov(0, 0), cov(1, 1))));
      const ZoneMask new_mask =
        zone_map_->evaluate_robot_zones(pose_pred, active_zone_mask_);
      if (new_mask != active_zone_mask_ ||
        cur_state != last_zone_eval_state_ ||
        cur_manual != last_zone_manual_global_)
      {
        active_zone_mask_ = new_mask;
        last_zone_eval_state_ = cur_state;
        last_zone_manual_global_ = cur_manual;
        active_zones_str_ = zone_map_->format_active_names(active_zone_mask_);
        if (blackbox_) {blackbox_->set_active_zones(active_zones_str_);}
        sync_effective_config_locked();
      }
      if (zone_map_->has_scan_mask_zones()) {
        active_scan = zone_map_->apply_scan_mask(
          active_scan, pose_pred, cur_state, pos_sigma);
      }
    }
    if (effective_filter_cfg_.active()) {
      active_scan = filter_scan(active_scan, effective_filter_cfg_);
    }

    out = core_->on_scan(active_scan);
    if (out.state == LocState::TRACKING && out.accepted) {
      retry_gate_.reset();
    }
    if (blackbox_) {
      blackbox_->record_scan(stamp_s, active_scan, out);
    }
    if (out.state == LocState::TRACKING && out.accepted &&
      out.reject_streak == 0 && !cfg_.pose_persist_path.empty() &&
      out.score >= 0.65 &&
      (stamp_s < last_pose_persist_s_ ||
      (stamp_s - last_pose_persist_s_) >= cfg_.pose_persist_interval_s))
    {
      should_persist = true;
      persist_hash = field_->map_hash();
      persist_pose = out.pose;
      last_pose_persist_s_ = stamp_s;
    }
  }
  if (should_persist) {
    save_persisted_pose(cfg_.pose_persist_path, persist_hash, persist_pose, stamp_s);
  }
  return out;
}

GlobalResult LocalizerPipeline::run_global_locked(
  const Scan & scan, double cur_stamp_s)
{
  GlobalResult g;
  if (!field_) {return g;}
  if (cfg_.global_async && global_worker_) {
    GlobalWorkerResult wres;
    if (global_worker_->poll_result(wres) && wres.result.valid) {
      g = std::move(wres.result);
      Pose2 odom_delta{};
      bool has_delta = false;
      {
        std::lock_guard<std::mutex> slk(sensor_mtx_);
        has_delta = odom_sync_.compute_delta(wres.stamp_s, cur_stamp_s, odom_delta);
      }
      if (has_delta) {
        OdomSyncBuffer::extrapolate_global_result(g, odom_delta);
      }
      return g;
    }
    Pose2 cur_odom{};
    bool has_cur = false;
    {
      std::lock_guard<std::mutex> slk(sensor_mtx_);
      has_cur = odom_sync_.latest_pose(cur_odom);
    }
    if (retry_gate_.should_submit(
        cur_stamp_s, has_cur, cur_odom, global_worker_->is_busy(),
        cfg_.global_retry_cooldown_s, cfg_.global_retry_move_m))
    {
      global_worker_->submit(cur_stamp_s, field_, scan);
      retry_gate_.mark_submitted(cur_stamp_s, has_cur, cur_odom);
    }
    return g;
  }
  const double ang_step = compute_adaptive_ang_step(*field_, scan);
  return global_correlative(
    *field_, scan, 3, ang_step, 8, cfg_.global_worker.max_time_ms);
}

void LocalizerPipeline::sync_effective_config_locked()
{
  CoreConfig eff_core = cfg_.core;
  ScanFilterConfig eff_filter = cfg_.filter;
  if (zone_map_ && active_zone_mask_.any()) {
    const auto cov = core_->last_cov();
    const double pos_sigma = std::sqrt(
      std::max(0.0, std::max(cov(0, 0), cov(1, 1))));
    zone_map_->apply_policy(
      active_zone_mask_, core_->state(), core_->is_manual_global(),
      pos_sigma, eff_core, eff_filter);
  }
  effective_filter_cfg_ = eff_filter;
  core_->set_options(eff_core);
}

bool LocalizerPipeline::has_map() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return field_ != nullptr;
}

LocState LocalizerPipeline::state() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_->state();
}

Pose2 LocalizerPipeline::pose() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_->pose();
}

Pose2 LocalizerPipeline::map_to_odom() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_->map_to_odom();
}

std::string LocalizerPipeline::map_hash() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return field_ ? field_->map_hash() : std::string{};
}

std::string LocalizerPipeline::active_zones() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return active_zones_str_;
}

}  // namespace sloc
