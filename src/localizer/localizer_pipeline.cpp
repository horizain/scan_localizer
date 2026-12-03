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

#include "scan_slam/localizer/localizer_pipeline.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <utility>

#include "global_retry_budget.hpp"
#include "scan_slam/common/logging.hpp"
#include "scan_slam/common/thread_utils.hpp"

namespace sloc
{

namespace
{

constexpr double kExternalHypWindowLin = 0.30;
constexpr double kExternalHypWindowAng = 0.20;
constexpr double kExternalHypMinScore = 0.85;
constexpr double kAlternateMinSepM = 0.30;
constexpr int kStableTrackingClearFrames = 3;

bool is_finite_positive(double v)
{
  return std::isfinite(v) && v > 0.0;
}

}  // namespace

CoreConfig LocalizerPipeline::build_fine_config(const CoreConfig & base)
{
  CoreConfig fine = base;
  fine.match_opt.window_lin = 0.10;
  fine.match_opt.window_ang = 0.05;
  fine.match_opt.huber_delta = 0.05;
  fine.match_opt.trim_dist = 0.20;
  fine.match_opt.max_iterations = 30;
  fine.min_inlier_ratio = 0.75;
  return fine;
}

LocalizerPipeline::LocalizerPipeline(PipelineConfig cfg)
: cfg_(std::move(cfg)), calib_monitor_(cfg_.online_calib)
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
    BlackboxConfig bb_cfg = cfg_.blackbox;
    if (bb_cfg.role.empty()) {bb_cfg.role = "localizer";}
    blackbox_ = std::make_shared<BlackboxRecorder>(bb_cfg);
    std::ostringstream coss;
    coss << "{\"matcher\":\"" << cfg_.matcher_name
         << "\",\"min_score\":" << cfg_.core.min_score
         << ",\"min_inlier\":" << cfg_.core.min_inlier_ratio
         << ",\"use_imu\":" << (cfg_.core.use_imu_yaw ? "true" : "false")
         << ",\"use_intensity\":" << (cfg_.core.use_intensity_frontend ? "true" : "false")
         << ",\"odom_timeout_s\":" << cfg_.odom_timeout_s << "}";
    blackbox_->set_config_json(coss.str());
  }
  if (cfg_.enable_resource_governor) {
    if (cfg_.governor.disk_watch_path == "/tmp" && !cfg_.blackbox.output_dir.empty()) {
      std::error_code ec;
      std::filesystem::path watch_p(cfg_.blackbox.output_dir);
      while (!watch_p.empty() && !std::filesystem::exists(watch_p, ec)) {
        const auto parent = watch_p.parent_path();
        if (parent == watch_p) {break;}
        watch_p = parent;
      }
      if (!watch_p.empty() && std::filesystem::exists(watch_p, ec)) {
        cfg_.governor.disk_watch_path = watch_p.string();
      }
    }
    governor_ = std::make_unique<gov::ResourceGovernor>(cfg_.governor);
    governor_->set_shed_callback([this](int shed_level, gov::GovernorState st) {
      governor_shed_level_.store(shed_level, std::memory_order_release);
      const double latest_ts = latest_scan_stamp_s_.load(std::memory_order_acquire);
      const double ts = (latest_ts > 0.0) ? latest_ts : std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      if (st == gov::GovernorState::kThermalThrottle) {
        emit_fault(make_fault(
          ts, FaultSource::kLocalizer, FaultSeverity::kWarn,
          FaultCode::kGovThermalThrottle, static_cast<double>(shed_level), 0.0,
          "resource governor entered THERMAL_THROTTLE"));
      } else if (st == gov::GovernorState::kOverloadShedding) {
        emit_fault(make_fault(
          ts, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kGovOverloadShedding, static_cast<double>(shed_level), 0.0,
          "resource governor entered OVERLOAD_SHEDDING"), true);
      }
    });
    governor_->set_anomaly_callback([this](const std::vector<gov::AnomalyEvent> & anoms) {
      const double latest_ts = latest_scan_stamp_s_.load(std::memory_order_acquire);
      const double ts = (latest_ts > 0.0) ? latest_ts : std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      for (const auto & a : anoms) {
        FaultCode fc = FaultCode::kGovRunawayThread;
        FaultSeverity sev = FaultSeverity::kError;
        bool trigger_bb = true;
        if (a.reason == "RSS_LIMIT_EXCEEDED") {
          fc = FaultCode::kGovRssLimitExceeded;
        } else if (a.reason == "CPU_FREQ_THROTTLED") {
          fc = FaultCode::kSysCpuFreqThrottled;
          sev = FaultSeverity::kWarn;
          trigger_bb = false;
        } else if (a.reason == "IO_STALL") {
          fc = FaultCode::kSysIoStall;
        } else if (a.reason == "MEMORY_PRESSURE") {
          fc = FaultCode::kSysMemoryPressure;
        } else if (a.reason == "CLOCK_JUMP") {
          fc = FaultCode::kSysClockJump;
          sev = FaultSeverity::kWarn;
        } else if (a.reason == "DISK_LOW") {
          fc = FaultCode::kSysDiskLow;
          trigger_bb = false;
          if (recorder_.is_recording()) {
            recorder_.stop();
            emit_fault(make_fault(
              ts, FaultSource::kLocalizer, sev, fc,
              a.value, static_cast<double>(a.tid),
              "sys_disk_low: auto-stopped SLOCRAW1 recording"), false);
            continue;
          }
        }
        emit_fault(make_fault(
          ts, FaultSource::kLocalizer, sev, fc,
          a.value, static_cast<double>(a.tid), a.name.c_str()), trigger_bb);
      }
    });
    governor_->set_process_snapshot_callback([this](const gov::SystemProcessSnapshot & snap) {
      gov::SystemProcessSnapshot aligned = snap;
      const double latest_ts = latest_scan_stamp_s_.load(std::memory_order_acquire);
      if (latest_ts > 0.0) {
        aligned.stamp_s = latest_ts;
        aligned.health.stamp_s = latest_ts;
      }
      if (blackbox_) {
        blackbox_->record_sys_snapshot(aligned);
      }
      if (recorder_.is_recording()) {
        recorder_.record_sys_proc_snapshot(aligned);
      }
    });
    if (blackbox_) {
      blackbox_->set_capture_callback([this](BlackboxTrigger reason) {
        if (governor_) {
          governor_->request_external_capture(
            std::string("BLACKBOX_") + blackbox_trigger_name(reason));
        }
      });
    }
    governor_->start();
  }
  if (!cfg_.control_socket_path.empty()) {
    std::string ipc_err;
    static_cast<void>(start_control_ipc(cfg_.control_socket_path, ipc_err));
  }
}

LocalizerPipeline::~LocalizerPipeline()
{
  if (governor_) {
    governor_->stop();
  }
  stop_control_ipc();
  stop_recording();
  global_worker_.reset();
  blackbox_.reset();
}

bool LocalizerPipeline::load_map(
  const OccupancyGrid & grid, bool keep_pose,
  const std::string & zones_json_path)
{
  auto copy = std::make_shared<OccupancyGrid>(grid);
  return load_map(std::move(copy), keep_pose, zones_json_path, "");
}

bool LocalizerPipeline::load_map(
  std::shared_ptr<OccupancyGrid> grid, bool keep_pose,
  const std::string & zones_json_path,
  const std::string & map_yaml_hint)
{
  if (!grid || grid->width <= 0 || grid->height <= 0 ||
    !is_finite_positive(grid->resolution))
  {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocMapLoadFailed, 0.0, 0.0, "invalid map dimensions or resolution"), true);
    return false;
  }
  const std::size_t expected_cells =
    static_cast<std::size_t>(grid->width) *
    static_cast<std::size_t>(grid->height);
  if (grid->cells.size() != expected_cells) {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocMapLoadFailed, static_cast<double>(grid->cells.size()),
      static_cast<double>(expected_cells), "map cell buffer size mismatch"), true);
    return false;
  }

  double sigma = 0.20;
  std::string matcher_name;
  double ndt_voxel = 0.5;
  std::string zones_cfg;
  bool zones_strict_hash = false;
  int pool_levels = 1;
  std::size_t max_mem_mb = 0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    sigma = cfg_.likelihood_sigma;
    matcher_name = cfg_.matcher_name;
    ndt_voxel = cfg_.ndt_voxel;
    zones_cfg = cfg_.semantic_zones_path;
    zones_strict_hash = cfg_.semantic_zones_strict_hash;
    pool_levels = cfg_.use_global_search ?
      std::clamp(cfg_.map_max_pool_levels, 1, 16) : 1;
    max_mem_mb = cfg_.map_max_memory_mb;
    if (cfg_.map_release_before_load && field_ != nullptr) {
      if (global_worker_) {global_worker_->invalidate();}
      field_.reset();
      grid_.reset();
      matcher_.reset();
      core_->set_map(nullptr);
      core_->set_matcher(nullptr);
    }
  }

  const ThreadCpuTimer mapbuild_cpu;
  auto field = std::make_shared<MapField>();
  if (!field->build(
      grid, sigma, 65, 25, pool_levels, true, max_mem_mb))
  {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      last_map_load_ok_ = false;
      last_map_load_error_ =
        "MapField::build failed (invalid map or memory limit exceeded)";
    }
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocMapLoadFailed, static_cast<double>(max_mem_mb), 0.0,
      "MapField::build failed"), true);
    return false;
  }
  auto matcher = make_matcher(matcher_name, grid.get(), ndt_voxel);
  if (!matcher) {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocMapLoadFailed, 0.0, 0.0, "make_matcher failed: " + matcher_name), true);
    return false;
  }
  const double mapbuild_cpu_ms = mapbuild_cpu.elapsed_ms();

  std::string eff_zones_path =
    zones_json_path.empty() ? zones_cfg : zones_json_path;
  if (eff_zones_path.empty() && !map_yaml_hint.empty()) {
    namespace fs = std::filesystem;
    fs::path zp(map_yaml_hint);
    zp.replace_extension(".zones.json");
    std::error_code ec;
    if (fs::exists(zp, ec) && !ec) {
      eff_zones_path = zp.string();
    }
  }

  std::shared_ptr<SemanticZoneMap> loaded_zones;
  if (!eff_zones_path.empty()) {
    auto zm = std::make_shared<SemanticZoneMap>();
    std::string zerr;
    if (load_semantic_zones_file(eff_zones_path, *zm, &zerr)) {
      const auto hm = zm->validate_against(*field, zones_strict_hash);
      if (hm == ZoneHashMatch::kExactHash || hm == ZoneHashMatch::kUnchecked ||
        hm == ZoneHashMatch::kMetaOnly)
      {
        loaded_zones = std::move(zm);
      } else {
        emit_fault(make_fault(
          active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kLocSemanticZoneLoadFailed, static_cast<double>(hm), 0.0,
          "semantic zones hash validation failed: " + eff_zones_path));
      }
    } else {
      emit_fault(make_fault(
        active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kLocSemanticZoneLoadFailed, 0.0, 0.0,
        "load_semantic_zones_file failed: " + zerr));
    }
  }

  std::lock_guard<std::mutex> lk(state_mtx_);
  const bool first = (field_ == nullptr);
  grid_ = std::move(grid);
  field_ = std::move(field);
  matcher_ = std::move(matcher);
  pending_hypotheses_.clear();
  global_alternates_.clear();
  stable_tracking_count_ = 0;
  if (global_worker_) {global_worker_->invalidate();}
  retry_gate_.reset();
  global_timeout_streak_ = 0;
  calib_monitor_.break_continuity();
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
  last_mapbuild_cpu_ms_ = mapbuild_cpu_ms;
  last_map_load_ok_ = true;
  last_map_load_error_.clear();

  if (first && !cfg_.pose_persist_path.empty() &&
    core_->state() == LocState::UNINIT)
  {
    PersistedPose saved;
    if (load_persisted_pose(cfg_.pose_persist_path, field_->map_hash(), saved)) {
      pending_hypotheses_.push_back(saved.pose);
    } else {
      std::error_code pec;
      if (std::filesystem::exists(cfg_.pose_persist_path, pec) && !pec) {
        emit_fault(make_fault(
          active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kWarn,
          FaultCode::kLocPosePersistLoadFailed, 0.0, 0.0,
          "persisted pose load or hash check failed"));
      }
    }
  }
  if (!first && !keep_pose) {
    core_->request_global(true);
  }
  return true;
}


bool LocalizerPipeline::register_zone_patch(
  const std::string & zone_id,
  const OccupancyGrid & patch_grid,
  double likelihood_sigma)
{
  if (zone_id.empty() || patch_grid.width <= 0 || patch_grid.height <= 0 ||
    patch_grid.resolution <= 0.0)
  {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocZonePatchFailed, 0.0, 0.0, "invalid zone patch grid: " + zone_id));
    return false;
  }
  auto f = std::make_shared<MapField>();
  const double sigma = std::clamp(likelihood_sigma, 0.03, 0.50);
  if (!f->build(patch_grid, sigma, cfg_.map_max_pool_levels, cfg_.map_max_memory_mb)) {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocZonePatchFailed, sigma, 0.0, "zone patch MapField::build failed: " + zone_id));
    return false;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  zone_patches_[zone_id] = std::move(f);
  if (zone_map_ && active_zone_mask_.any()) {
    sync_effective_config_locked();
  }
  return true;
}

bool LocalizerPipeline::register_zone_patch_yaml(
  const std::string & zone_id,
  const std::string & yaml_path,
  double likelihood_sigma)
{
  OccupancyGrid g;
  std::string err;
  if (!sloc::load_map_yaml(yaml_path, g, err)) {
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocZonePatchFailed, 0.0, 0.0, "zone patch yaml load failed: " + err));
    return false;
  }
  return register_zone_patch(zone_id, g, likelihood_sigma);
}

void LocalizerPipeline::clear_zone_patches()
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  zone_patches_.clear();
  if (!active_patch_zone_.empty()) {
    active_patch_zone_.clear();
    if (core_ && field_) {
      core_->set_map(field_);
    }
  }
}

bool LocalizerPipeline::load_map_yaml(
  const std::string & yaml_path, bool keep_pose,
  const std::string & zones_json_path)
{
  auto grid = std::make_shared<OccupancyGrid>();
  std::string err;
  if (!sloc::load_map_yaml(yaml_path, *grid, err)) {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      last_map_load_ok_ = false;
      last_map_load_error_ = err;
    }
    emit_fault(make_fault(
      active_scan_stamp_s_, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocMapLoadFailed, 0.0, 0.0, "load_map_yaml failed: " + err), true);
    return false;
  }
  return load_map(std::move(grid), keep_pose, zones_json_path, yaml_path);
}

void LocalizerPipeline::set_initial_pose(const Pose2 & pose, const Cov3 & cov)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (global_worker_) {global_worker_->invalidate();}
  retry_gate_.reset();
  global_timeout_streak_ = 0;
  calib_monitor_.break_continuity();
  pending_hypotheses_.clear();
  global_alternates_.clear();
  stable_tracking_count_ = 0;
  core_->set_initial_pose(pose, cov);
}

void LocalizerPipeline::add_hypotheses(const std::vector<Pose2> & poses)
{
  if (poses.empty()) {return;}
  std::lock_guard<std::mutex> lk(state_mtx_);
  stable_tracking_count_ = 0;
  if (core_->state() == LocState::TRACKING ||
    core_->state() == LocState::DEGRADED)
  {
    core_->add_hypotheses(poses);
    pending_hypotheses_.clear();
  } else {
    pending_hypotheses_ = poses;
    if (core_->state() == LocState::UNINIT && field_ != nullptr) {
      core_->request_global(true);
    }
  }
}

bool LocalizerPipeline::request_global(bool manual, double trigger_stamp_s)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  const bool ok = core_->request_global(manual);
  if (ok) {
    stable_tracking_count_ = 0;
    if (global_worker_) {global_worker_->invalidate();}
    retry_gate_.reset();
    calib_monitor_.break_continuity();
    if (blackbox_) {
      double stamp_s = trigger_stamp_s;
      if (active_scan_stamp_s_ > 0.0) {
        stamp_s = active_scan_stamp_s_;
      }
      blackbox_->trigger(stamp_s, BlackboxTrigger::kExternalRequest);
    }
  }
  return ok;
}

void LocalizerPipeline::set_fine_mode(bool on)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  fine_on_ = on;
  sync_effective_config_locked();
}

bool LocalizerPipeline::set_matcher(const std::string & name)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (grid_) {
    auto m = make_matcher(name, grid_.get(), cfg_.ndt_voxel);
    if (!m) {return false;}
    matcher_ = std::move(m);
    core_->set_matcher(matcher_);
  }
  cfg_.matcher_name = name;
  return true;
}

void LocalizerPipeline::update_runtime_config(
  const CoreConfig & core_cfg,
  const ScanFilterConfig & filter_cfg,
  bool use_global_search,
  double global_retry_cooldown_s,
  double global_retry_move_m,
  double odom_timeout_s,
  double pose_persist_interval_s,
  bool semantic_zones_strict_hash)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  cfg_.core = core_cfg;
  cfg_.filter = filter_cfg;
  cfg_.use_global_search = use_global_search;
  cfg_.global_retry_cooldown_s = std::max(0.0, global_retry_cooldown_s);
  cfg_.global_retry_move_m = std::max(0.0, global_retry_move_m);
  cfg_.odom_timeout_s = odom_timeout_s;
  cfg_.pose_persist_interval_s = pose_persist_interval_s;
  cfg_.semantic_zones_strict_hash = semantic_zones_strict_hash;
  sync_effective_config_locked();
}

void LocalizerPipeline::update_global_worker(const GlobalWorkerConfig & wcfg)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  cfg_.global_worker = wcfg;
  global_timeout_streak_ = 0;
  if (global_worker_) {
    global_worker_->update_config(wcfg);
  }
}

void LocalizerPipeline::set_online_calib_config(const OnlineCalibConfig & cfg)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  cfg_.online_calib = cfg;
  calib_monitor_.set_config(cfg);
}

void LocalizerPipeline::reset_online_calib()
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  calib_monitor_.reset();
}

void LocalizerPipeline::push_odom(
  double stamp_s, const Pose2 & odom_pose,
  double vx, double vy, double wz)
{
  double iy = 0.0;
  bool ist = false;
  std::shared_ptr<BlackboxRecorder> bb;
  if (recorder_.is_recording()) {
    recorder_.record_odom(stamp_s, odom_pose, vx, vy, wz);
  }
  {
    std::lock_guard<std::mutex> slk(sensor_mtx_);
    odom_sync_.push(stamp_s, odom_pose, vx, vy, wz);
    odom_ever_received_ = true;
    iy = imu_yaw_;
    ist = imu_started_;
    bb = blackbox_;
  }
  if (bb) {
    bb->record_odom(stamp_s, odom_pose, iy, ist, vx, vy, wz);
  }
}

bool LocalizerPipeline::push_imu_gyro(
  double stamp_s, double wz, double max_dt_s, double * rejected_dt_out)
{
  recorder_.record_imu(stamp_s, wz);
  if (!std::isfinite(stamp_s) || !std::isfinite(wz)) {
    emit_fault(make_fault(
      0.0, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kImuNonFinite, 0.0, 0.0, "non-finite IMU stamp or wz"));
    return true;
  }
  if (blackbox_) {
    blackbox_->record_imu(stamp_s, wz);
  }
  double rejected_dt = 0.0;
  bool dt_rejected = false;
  {
    std::lock_guard<std::mutex> slk(sensor_mtx_);
    if (!imu_started_) {
      imu_started_ = true;
      last_imu_stamp_s_ = stamp_s;
      last_imu_wz_ = wz;
      return true;
    }
    const double dt = stamp_s - last_imu_stamp_s_;
    if (dt <= 0.0 || (max_dt_s > 0.0 && dt > max_dt_s)) {
      last_imu_stamp_s_ = stamp_s;
      last_imu_wz_ = wz;
      if (rejected_dt_out != nullptr) {
        *rejected_dt_out = dt;
      }
      rejected_dt = dt;
      dt_rejected = true;
    } else {
      const double prev_wz = last_imu_wz_;
      last_imu_stamp_s_ = stamp_s;
      last_imu_wz_ = wz;
      imu_yaw_ += 0.5 * (prev_wz + wz) * dt;
      pending_imu_dt_ += dt;
      has_pending_imu_ = true;
    }
  }
  if (dt_rejected) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kImuDtRejected, rejected_dt, max_dt_s, "IMU dt out of valid range"));
    return false;
  }
  return true;
}

bool LocalizerPipeline::lookup_odom(
  double stamp_s, Pose2 & out, double timeout_s,
  bool & stale, double & stale_age_s) const
{
  std::lock_guard<std::mutex> slk(sensor_mtx_);
  return odom_sync_.lookup(stamp_s, out, timeout_s, stale, stale_age_s);
}

void LocalizerPipeline::estimate_twist(
  double stamp_s, double max_imu_dt_s,
  double & vx, double & vy, double & wz) const
{
  bool use_imu = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    use_imu = cfg_.core.use_imu_yaw;
  }
  std::lock_guard<std::mutex> slk(sensor_mtx_);
  const double query_s = stamp_s > 0.0 ? stamp_s : odom_sync_.latest_stamp();
  odom_sync_.estimate_twist(query_s, vx, vy, wz);
  if (use_imu && imu_started_ &&
    (query_s - last_imu_stamp_s_) < max_imu_dt_s)
  {
    wz = last_imu_wz_;
  }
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
  bool found = false;
  bool ever_odom = false;
  {
    std::lock_guard<std::mutex> slk(sensor_mtx_);
    found = odom_sync_.lookup(
      stamp_s, odom_at_scan, cfg_.odom_timeout_s, odom_stale, stale_age_s);
    ever_odom = odom_ever_received_;
    have_odom = found && !odom_stale;
  }
  if (odom_stale) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kOdomStale, stale_age_s, cfg_.odom_timeout_s, "odom lookup stale"), true);
  } else if (!found && ever_odom) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kOdomUnavailable, 0.0, 0.0, "odom unavailable at scan stamp"));
  }
  return process_scan_with_odom(
    stamp_s, active_scan, have_odom, odom_at_scan, false, nullptr);
}


namespace
{
Scan fuse_stacked_scans(
  const Pose2 & cur_odom,
  const std::deque<std::pair<Pose2, Scan>> & entries)
{
  if (entries.size() <= 1u) {
    return entries.empty() ? Scan{} : entries.back().second;
  }
  // 以当前帧各束为锚点，仅融合历史帧中落在同一物理表面（距离 <= 0.12 m）的近邻观测，
  // 杜绝墙角/遮挡边界跨深度平均产生悬空鬼影，同时保持束数与顺序不变。
  const Scan & cur = entries.back().second;
  if (cur.points.empty()) {
    return cur;
  }
  constexpr int kBins = 720;
  constexpr double kInvBin = static_cast<double>(kBins) / (2.0 * M_PI);
  constexpr double kGate2 = 0.08 * 0.08;

  std::vector<Vec2> sum_pts = cur.points;
  std::vector<int> cnt(cur.points.size(), 1);
  const bool has_int = cur.hasIntensities();
  std::vector<double> sum_int(cur.points.size(), 0.0);
  if (has_int) {
    for (std::size_t i = 0; i < cur.points.size(); ++i) {
      sum_int[i] = static_cast<double>(cur.intensities[i]);
    }
  }

  // 建立当前帧极角桶索引（每桶 1°）
  std::vector<std::vector<std::size_t>> bin_anchors(static_cast<std::size_t>(kBins));
  for (std::size_t i = 0; i < cur.points.size(); ++i) {
    double ang = std::atan2(cur.points[i].y(), cur.points[i].x()) + M_PI;
    if (ang >= 2.0 * M_PI) {ang -= 2.0 * M_PI;}
    const int b = std::clamp(static_cast<int>(ang * kInvBin), 0, kBins - 1);
    bin_anchors[static_cast<std::size_t>(b)].push_back(i);
  }

  const Pose2 inv_cur = cur_odom.inverse();
  for (std::size_t ei = 0; ei + 1u < entries.size(); ++ei) {
    const Pose2 rel = inv_cur * entries[ei].first;
    const double c = std::cos(rel.theta);
    const double s_ang = std::sin(rel.theta);
    const Scan & hist = entries[ei].second;
    const bool hist_int = has_int && hist.hasIntensities();
    for (std::size_t j = 0; j < hist.points.size(); ++j) {
      const Vec2 hp(
        rel.x + c * hist.points[j].x() - s_ang * hist.points[j].y(),
        rel.y + s_ang * hist.points[j].x() + c * hist.points[j].y());
      double ang = std::atan2(hp.y(), hp.x()) + M_PI;
      if (ang >= 2.0 * M_PI) {ang -= 2.0 * M_PI;}
      const int b0 = std::clamp(static_cast<int>(ang * kInvBin), 0, kBins - 1);
      int best_idx = -1;
      double best_d2 = kGate2;
      for (int db = -1; db <= 1; ++db) {
        const int b = (b0 + db + kBins) % kBins;
        for (const std::size_t ai : bin_anchors[static_cast<std::size_t>(b)]) {
          const double d2 = (cur.points[ai] - hp).squaredNorm();
          if (d2 < best_d2) {
            best_d2 = d2;
            best_idx = static_cast<int>(ai);
          }
        }
      }
      if (best_idx >= 0) {
        const auto bi = static_cast<std::size_t>(best_idx);
        sum_pts[bi] += hp;
        if (hist_int) {
          sum_int[bi] += static_cast<double>(hist.intensities[j]);
        }
        ++cnt[bi];
      }
    }
  }

  Scan out = cur;
  for (std::size_t i = 0; i < out.points.size(); ++i) {
    const double inv_n = 1.0 / static_cast<double>(cnt[i]);
    out.points[i] = sum_pts[i] * inv_n;
    if (has_int) {
      out.intensities[i] = static_cast<float>(sum_int[i] * inv_n);
    }
  }
  return out;
}
}  // namespace

CoreOutput LocalizerPipeline::process_scan_with_odom(
  double stamp_s, const Scan & scan,
  bool have_odom, const Pose2 & odom_at_scan,
  bool prefiltered_base_scan, double * scan_ms_out)
{
  const ScopedThreadName scoped_name("sloc_match");
  Scan active_scan = scan;
  CoreOutput out;
  bool should_persist = false;
  std::string persist_path;
  std::string persist_hash;
  Pose2 persist_pose{};
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!field_) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kLocNoMap, 0.0, 0.0, "scan received before map loaded"));
      return out;
    }
    if (last_scan_stamp_s_ > -1e17) {
      if (stamp_s < last_scan_stamp_s_) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
          FaultCode::kTimestampRollback, stamp_s, last_scan_stamp_s_,
          "scan timestamp rolled back"), false, BlackboxTrigger::kNone, false);
      } else if (governor_) {
        governor_->report_scan_dt_ms((stamp_s - last_scan_stamp_s_) * 1000.0);
      }
    }
    last_scan_stamp_s_ = stamp_s;
    latest_scan_stamp_s_.store(stamp_s, std::memory_order_release);
    if (scan.points.empty()) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kEmptyOrInvalidScan, 0.0, 0.0, "empty input scan"), true);
    }
    active_scan_stamp_s_ = stamp_s;
    if (have_odom) {
      core_->on_odom(odom_at_scan);
    } else {
      core_->on_odom_unavailable();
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
      Pose2 pose_pred = core_->pose();
      if (have_odom) {
        pose_pred = core_->map_to_odom() * odom_at_scan;
      }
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
        const bool mask_changed = (new_mask != active_zone_mask_);
        active_zone_mask_ = new_mask;
        last_zone_eval_state_ = cur_state;
        last_zone_manual_global_ = cur_manual;
        if (mask_changed) {
          active_zones_str_ = zone_map_->format_active_names(active_zone_mask_);
          if (blackbox_) {blackbox_->set_active_zones(active_zones_str_);}
        }
        sync_effective_config_locked();
      }
      if (prefiltered_base_scan) {
        if (effective_filter_cfg_.range_max > 0.0 ||
          effective_filter_cfg_.outlier_radius != cfg_.filter.outlier_radius ||
          effective_filter_cfg_.jump_edge_thresh_m != cfg_.filter.jump_edge_thresh_m ||
          effective_filter_cfg_.max_grazing_angle_deg != cfg_.filter.max_grazing_angle_deg)
        {
          active_scan = filter_scan(active_scan, effective_filter_cfg_);
        }
      }
      if (zone_map_->has_scan_mask_zones()) {
        active_scan = zone_map_->apply_scan_mask(
          active_scan, pose_pred, cur_state, pos_sigma);
      }
    }
    if (!prefiltered_base_scan && effective_filter_cfg_.active()) {
      active_scan = filter_scan(active_scan, effective_filter_cfg_);
    }

    last_scan_ = active_scan;
    has_last_scan_ = true;

    const auto t_scan0 = std::chrono::steady_clock::now();
    const ThreadCpuTimer match_cpu;
    const int eff_stack = std::clamp(
      zone_map_ ? active_stack_frames_ : cfg_.scan_stack_frames, 1, 8);
    if (eff_stack > 1 && have_odom) {
      bool low_speed = true;
      if (!scan_stack_buf_.empty()) {
        const auto & prev = scan_stack_buf_.back();
        const double dt = stamp_s - prev.stamp_s;
        if (dt > 1e-3 && dt < 2.0) {
          const Pose2 d = prev.odom.inverse() * odom_at_scan;
          const double lin_v = std::hypot(d.x, d.y) / dt;
          const double ang_v = std::abs(d.theta) / dt;
          if (lin_v > cfg_.scan_stack_max_speed_mps ||
            ang_v > cfg_.scan_stack_max_yaw_rate_rps)
          {
            low_speed = false;
          }
        } else if (dt <= 0.0 || dt >= 2.0) {
          low_speed = false;
        }
      }
      if (!low_speed) {
        scan_stack_buf_.clear();
      }
      scan_stack_buf_.push_back({stamp_s, odom_at_scan, active_scan});
      while (static_cast<int>(scan_stack_buf_.size()) > eff_stack) {
        scan_stack_buf_.pop_front();
      }
      if (scan_stack_buf_.size() >= 2u) {
        std::deque<std::pair<Pose2, Scan>> pairs;
        for (const auto & e : scan_stack_buf_) {
          pairs.emplace_back(e.odom, e.scan);
        }
        active_scan = fuse_stacked_scans(odom_at_scan, pairs);
      }
    } else if (!scan_stack_buf_.empty()) {
      scan_stack_buf_.clear();
    }
    if (recorder_.is_recording()) {
      recorder_.record_scan(
        stamp_s, have_odom ? odom_at_scan : Pose2{}, scan, have_odom);
    }
    if (cfg_.enable_active_shedding &&
      governor_shed_level_.load(std::memory_order_acquire) >= 2 &&
      !fine_on_ && active_scan.points.size() > 180u)
    {
      Scan shed_scan;
      const std::size_t npts = active_scan.points.size();
      const bool has_int = active_scan.hasIntensities();
      shed_scan.points.reserve((npts + 1u) / 2u);
      if (has_int) {shed_scan.intensities.reserve((npts + 1u) / 2u);}
      for (std::size_t i = 0; i < npts; i += 2u) {
        shed_scan.points.push_back(active_scan.points[i]);
        if (has_int) {shed_scan.intensities.push_back(active_scan.intensities[i]);}
      }
      out = core_->on_scan(shed_scan);
    } else {
      out = core_->on_scan(active_scan);
    }
    last_match_cpu_ms_ = match_cpu.elapsed_ms();
    if (recorder_.is_recording()) {
      RecordedLocalizerResult lres{};
      lres.stamp_s = stamp_s;
      lres.pose = out.pose;
      lres.map_to_odom = core_->map_to_odom();
      lres.score = static_cast<float>(out.score);
      lres.inlier_ratio = static_cast<float>(out.inlier_ratio);
      lres.raw_score = static_cast<float>(out.diag.raw_score);
      lres.raw_inlier = static_cast<float>(out.diag.raw_inlier);
      lres.wall_visibility = static_cast<float>(out.diag.wall_visibility);
      lres.frontier_visibility = static_cast<float>(out.diag.frontier_visibility);
      lres.short_ratio = static_cast<float>(out.diag.short_ratio);
      lres.frontier_ratio = static_cast<float>(out.diag.frontier_ratio);
      lres.mahal_dist = static_cast<float>(out.diag.mahal_dist);
      lres.match_cpu_ms = static_cast<float>(last_match_cpu_ms_);
      lres.gyro_bias = static_cast<float>(core_->gyro_bias());
      lres.reject_streak = out.reject_streak;
      lres.reject_flags = out.diag.reject_flags;
      lres.state = static_cast<std::uint8_t>(out.state);
      lres.accepted = out.accepted;
      lres.fine_on = fine_on_;
      lres.odom_jump = out.diag.odom_jump;
      lres.kidnap_triggered = out.diag.kidnap_triggered;
      lres.ekf_solve_failed = out.diag.ekf_solve_failed;
      lres.ekf_update_clamped = out.diag.ekf_update_clamped;
      lres.gyro_bias_saturated = out.diag.gyro_bias_saturated;
      lres.global_timeout_lost = out.diag.global_timeout_lost;
      recorder_.record_localizer_result(lres);
      if (last_sys_stat_stamp_s_ < -1e17 || (stamp_s - last_sys_stat_stamp_s_) >= 1.0) {
        last_sys_stat_stamp_s_ = stamp_s;
        RecordedSysStat st{};
        st.stamp_s = stamp_s;
        st.rss_mb = read_process_rss_mb();
        st.match_cpu_ms = static_cast<float>(last_match_cpu_ms_);
        st.worker_cpu_ms = static_cast<float>(
          global_worker_ ? global_worker_->last_cpu_ms() : 0.0);
        st.queue_depth = static_cast<std::uint32_t>(recorder_.queue_depth());
        st.recorder_dropped = recorder_.dropped_records();
        st.worker_dropped = global_worker_ ? global_worker_->dropped_count() : 0u;
        st.total_faults = total_faults();
        if (governor_) {
          const auto gst = governor_->last_status();
          const auto & h = gst.health;
          st.system_cpu_pct = static_cast<float>(gst.system_cpu_pct);
          st.max_temp_c = static_cast<float>(gst.max_temp_c);
          st.governor_state = static_cast<std::uint8_t>(gst.state);
          st.shed_level = static_cast<std::uint8_t>(std::max(0, gst.shed_level));
          st.temp_valid = gst.temp_valid;
          st.iowait_pct = static_cast<float>(h.iowait_pct);
          st.cpu_freq_ratio = static_cast<float>(h.cpu_freq_ratio);
          st.cpu_freq_valid = h.cpu_freq_valid;
          st.psi_cpu_some10 = static_cast<float>(h.psi_cpu_some10);
          st.psi_mem_some10 = static_cast<float>(h.psi_mem_some10);
          st.psi_io_some10 = static_cast<float>(h.psi_io_some10);
          st.mem_available_mb = static_cast<float>(h.mem_available_mb);
          st.swap_used_mb = static_cast<float>(h.swap_used_mb);
          st.disk_free_mb = static_cast<float>(h.disk_free_mb);
          st.disk_valid = h.disk_valid;
          st.loadavg_1m = static_cast<float>(h.loadavg_1m);
          st.wakeup_jitter_ms = static_cast<float>(h.wakeup_jitter_ms);
          st.clock_jump_ms = static_cast<float>(h.clock_jump_ms);
          st.d_state_count = h.d_state_count;
          st.pgmajfault_delta = static_cast<std::uint32_t>(
            std::min<std::uint64_t>(h.pgmajfault_delta, 0xFFFFFFFFu));
        }
        recorder_.record_sys_stat(st);
      }
    }
    const double scan_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t_scan0).count();
    if (scan_ms_out != nullptr) {
      *scan_ms_out = scan_ms;
    }
    if (out.state == LocState::TRACKING && out.accepted) {
      retry_gate_.reset();
    }
    calib_monitor_.update(
      out.pose, odom_at_scan,
      have_odom && out.state == LocState::TRACKING && out.accepted,
      out.score, out.inlier_ratio);
    const auto cstat = calib_monitor_.status();
    if (cstat.alarm != last_calib_alarm_) {
      if (cstat.alarm == CalibAlarm::kOdomScaleDrift || cstat.alarm == CalibAlarm::kBoth) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kCalibOdomScaleDrift, cstat.odom_linear_scale, cstat.odom_angular_scale,
          "online calib alarm: odom scale drift"), true);
      }
      if (cstat.alarm == CalibAlarm::kExtrinsicLoosened || cstat.alarm == CalibAlarm::kBoth) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kCalibExtrinsicLoosened,
          std::hypot(cstat.extrinsic_dx_m, cstat.extrinsic_dy_m), cstat.extrinsic_dyaw_rad,
          "online calib alarm: lidar extrinsic loosened"), true);
      }
      last_calib_alarm_ = cstat.alarm;
    }
    if (global_worker_) {
      const std::uint64_t wd = global_worker_->dropped_count();
      if (wd > last_worker_dropped_) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
          FaultCode::kLocGlobalWorkerDropped, static_cast<double>(wd - last_worker_dropped_),
          static_cast<double>(wd), "async global worker dropped request"));
        last_worker_dropped_ = wd;
      }
    }
    {
      const std::uint64_t rd = recorder_.dropped_records();
      if (rd > last_recorder_dropped_) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
          FaultCode::kRecorderDropped, static_cast<double>(rd - last_recorder_dropped_),
          static_cast<double>(rd), "slocds recorder queue full dropped records"));
        last_recorder_dropped_ = rd;
      }
      const std::uint64_t rw = recorder_.write_errors();
      if (rw > last_recorder_write_errors_) {
        emit_fault(make_fault(
          stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kRecorderWriteFailed, static_cast<double>(rw - last_recorder_write_errors_),
          static_cast<double>(rw), "slocds recorder write error"));
        last_recorder_write_errors_ = rw;
      }
    }
    record_core_output_faults(stamp_s, out, last_reported_state_);
    last_reported_state_ = out.state;
    if (blackbox_) {
      const bool recovering = out.state == LocState::GLOBAL || out.state == LocState::LOST;
      if (recovering && (!global_capture_active_ || stamp_s < last_global_checkpoint_s_ ||
        stamp_s - last_global_checkpoint_s_ >= 20.0))
      {
        blackbox_->checkpoint_global(stamp_s, true);
        global_capture_active_ = true;
        last_global_checkpoint_s_ = stamp_s;
      }
      blackbox_->record_scan(stamp_s, active_scan, out);
      if (!recovering && global_capture_active_) {
        blackbox_->checkpoint_global(stamp_s, false);
        global_capture_active_ = false;
      }
    }
    if (out.state == LocState::TRACKING && out.accepted &&
      out.reject_streak == 0)
    {
      ++stable_tracking_count_;
      if (stable_tracking_count_ >= kStableTrackingClearFrames) {
        global_timeout_streak_ = 0;
        if (!pending_hypotheses_.empty() || !global_alternates_.empty()) {
          pending_hypotheses_.clear();
          global_alternates_.clear();
        }
      }
      if (!cfg_.pose_persist_path.empty() && out.score >= 0.65 &&
        (stamp_s < last_pose_persist_s_ ||
        (stamp_s - last_pose_persist_s_) >= cfg_.pose_persist_interval_s))
      {
        should_persist = true;
        persist_path = cfg_.pose_persist_path;
        persist_hash = field_->map_hash();
        persist_pose = out.pose;
        last_pose_persist_s_ = stamp_s;
      }
    } else {
      stable_tracking_count_ = 0;
    }
  }
  if (should_persist) {
    if (!save_persisted_pose(persist_path, persist_hash, persist_pose, stamp_s)) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocPosePersistSaveFailed, 0.0, 0.0,
        "save_persisted_pose failed: " + persist_path));
    }
  }
  return out;
}

bool LocalizerPipeline::nomotion_update(
  double stamp_s, CoreOutput & out, double * scan_ms_out)
{
  const ScopedThreadName scoped_name("sloc_match");
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (!field_ || !has_last_scan_) {return false;}
  active_scan_stamp_s_ = stamp_s;
  const auto t_scan0 = std::chrono::steady_clock::now();
  const ThreadCpuTimer match_cpu;
  out = core_->on_scan(last_scan_);
  last_match_cpu_ms_ = match_cpu.elapsed_ms();
  const double scan_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_scan0).count();
  if (scan_ms_out != nullptr) {
    *scan_ms_out = scan_ms;
  }
  record_core_output_faults(stamp_s, out, last_reported_state_);
  last_reported_state_ = out.state;
  if (blackbox_) {
    blackbox_->record_scan(stamp_s, last_scan_, out);
  }
  return true;
}

GlobalResult LocalizerPipeline::run_global_locked(
  const Scan & scan, double cur_stamp_s)
{
  GlobalResult out;
  if (!field_ || !matcher_) {return out;}

  if (!pending_hypotheses_.empty()) {
    MatchOptions vo = cfg_.core.match_opt;
    vo.window_lin = kExternalHypWindowLin;
    vo.window_ang = kExternalHypWindowAng;
    struct ExtCand
    {
      double score;
      Pose2 pose;
    };
    std::vector<ExtCand> verified;
    for (const auto & h : pending_hypotheses_) {
      const auto r = matcher_->match(*field_, h, scan, vo);
      if (r.valid && std::isfinite(r.score)) {
        double vis = 1.0;
        if (cfg_.core.use_visibility_check && scan.points.size() >= 16u) {
          vis = beam_visibility_consistency(*field_, r.pose, scan, true);
        }
        const double eff_s = r.score * vis;
        if (eff_s >= cfg_.core.hyp_min_score) {
          verified.push_back({eff_s, r.pose});
        }
      }
    }
    pending_hypotheses_.clear();
    std::sort(
      verified.begin(), verified.end(),
      [](const ExtCand & a, const ExtCand & b) {return a.score > b.score;});
    if (!verified.empty() && verified[0].score >= kExternalHypMinScore) {
      out.valid = true;
      out.pose = verified[0].pose;
      out.score = verified[0].score;
      global_alternates_.clear();
      for (std::size_t i = 1; i < verified.size(); ++i) {
        out.alternates.push_back(verified[i].pose);
        if (std::hypot(
            verified[i].pose.x - out.pose.x,
            verified[i].pose.y - out.pose.y) > kAlternateMinSepM)
        {
          global_alternates_.push_back(verified[i].pose);
        }
      }
      return out;
    }
  }

  GlobalResult g;
  if (cfg_.global_async && global_worker_) {
    GlobalWorkerResult wres;
    if (global_worker_->poll_result(wres)) {
      global_timeout_streak_ = detail::timeout_streak_after_result(
        global_timeout_streak_, wres.result);
      if (wres.result.valid) {
        g = std::move(wres.result);
        Pose2 odom_delta{};
        bool has_delta = false;
        {
          std::lock_guard<std::mutex> slk(sensor_mtx_);
          has_delta = odom_sync_.compute_delta(wres.stamp_s, cur_stamp_s, odom_delta);
        }
        const Pose2 raw_pose = g.pose;
        if (has_delta) {
          OdomSyncBuffer::extrapolate_global_result(g, odom_delta);
        }
        std::ostringstream result_log;
        result_log << "id=" << wres.request_id << " timed_out=" << g.timed_out
                   << " expanded=" << g.expanded_nodes << " raw_score=" << g.score
                   << " raw_pose=" << raw_pose.x << "," << raw_pose.y << "," << raw_pose.theta
                   << " odom_ok=" << has_delta << " odom_delta=" << odom_delta.x << ","
                   << odom_delta.y << "," << odom_delta.theta << " pose=" << g.pose.x << ","
                   << g.pose.y << "," << g.pose.theta << " alternates=" << g.alternates.size()
                   << " age_s=" << cur_stamp_s - wres.stamp_s
                   << " timeout_streak=" << global_timeout_streak_
                   << " next_budget_ms=" << effective_global_budget_ms_locked();
        log_message(LogLevel::kInfo, "GLOBAL_RESULT", result_log.str());
      } else {
        if (wres.result.timed_out) {
          emit_fault(make_fault(
            cur_stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
            FaultCode::kLocGlobalSearchTimeout, wres.elapsed_ms,
            static_cast<double>(global_timeout_streak_), "async global search timed out"), true);
        }
        emit_fault(make_fault(
          cur_stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
          FaultCode::kLocGlobalSearchFailed, wres.elapsed_ms,
          static_cast<double>(wres.result.expanded_nodes),
          "async global search returned invalid result"), true);
        const double next_budget_ms = effective_global_budget_ms_locked();
        if (cur_stamp_s < last_global_fail_log_s_ ||
          (cur_stamp_s - last_global_fail_log_s_) >= 1.0)
        {
          last_global_fail_log_s_ = cur_stamp_s;
          log_message(
            LogLevel::kWarn, "LocalizerPipeline",
            "async global search returned invalid result (elapsed_ms=" +
            std::to_string(wres.elapsed_ms) +
            ", timed_out=" + std::string(wres.result.timed_out ? "true" : "false") +
            ", expanded=" + std::to_string(wres.result.expanded_nodes) +
            ", timeout_streak=" + std::to_string(global_timeout_streak_) +
            ", next_budget_ms=" + std::to_string(next_budget_ms) + ")");
        }
      }
    }
    if (!g.valid) {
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
        global_worker_->submit(
          cur_stamp_s, field_, scan, effective_global_budget_ms_locked());
        retry_gate_.mark_submitted(cur_stamp_s, has_cur, cur_odom);
      }
      return out;
    }
  } else {
    const ThreadCpuTimer global_cpu;
    const double ang_step = compute_adaptive_ang_step(*field_, scan);
    g = global_correlative(
      *field_, scan, std::max(1, cfg_.global_worker.beams_subsample),
      ang_step, 8, effective_global_budget_ms_locked());
    last_sync_global_cpu_ms_ = global_cpu.elapsed_ms();
    global_timeout_streak_ = detail::timeout_streak_after_result(global_timeout_streak_, g);
    if (g.timed_out) {
      emit_fault(make_fault(
        cur_stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGlobalSearchTimeout, last_sync_global_cpu_ms_,
        static_cast<double>(global_timeout_streak_), "sync global search timed out"), true);
    }
    if (!g.valid) {
      emit_fault(make_fault(
        cur_stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kLocGlobalSearchFailed, last_sync_global_cpu_ms_,
        static_cast<double>(g.expanded_nodes), "sync global search returned invalid result"), true);
    }
  }
  if (!g.valid) {return out;}

  global_alternates_.clear();
  for (const auto & a : g.alternates) {
    const double d = std::hypot(a.x - g.pose.x, a.y - g.pose.y);
    if (d > kAlternateMinSepM) {
      global_alternates_.push_back(a);
    }
  }
  return g;
}

double LocalizerPipeline::effective_global_budget_ms_locked() const
{
  const double base = cfg_.global_worker.max_time_ms;
  if (!std::isfinite(base) || base <= 0.0 || global_timeout_streak_ <= 0) {
    return base;
  }
  const double mult = static_cast<double>(1 << std::min(global_timeout_streak_, 4));
  const double cap = std::max(6000.0, base * 4.0);
  return std::min(base * mult, cap);
}

void LocalizerPipeline::sync_effective_config_locked()
{
  CoreConfig eff_core = cfg_.core;
  ScanFilterConfig eff_filter = cfg_.filter;
  active_stack_frames_ = cfg_.scan_stack_frames;
  if (zone_map_ && active_zone_mask_.any()) {
    const auto cov = core_->last_cov();
    const double pos_sigma = std::sqrt(
      std::max(0.0, std::max(cov(0, 0), cov(1, 1))));
    zone_map_->apply_policy(
      active_zone_mask_, core_->state(), core_->is_manual_global(),
      pos_sigma, eff_core, eff_filter);
  }
  if (fine_on_) {
    eff_core = build_fine_config(eff_core);
  }
  effective_filter_cfg_ = eff_filter;
  core_->set_options(eff_core);
  if (field_ && !zone_patches_.empty()) {
    std::string target_patch_id;
    std::shared_ptr<const MapField> target_patch_field;
    int best_prio = -1000000;
    if (zone_map_ && active_zone_mask_.any()) {
      const auto & zs = zone_map_->zones();
      for (std::size_t i = 0; i < zs.size() && i < kMaxSemanticZones; ++i) {
        if (!active_zone_mask_.test(i) || zs[i].scope != ZoneScope::kRobotPose) {
          continue;
        }
        auto it = zone_patches_.find(zs[i].id);
        if (it == zone_patches_.end()) {
          it = zone_patches_.find(zs[i].name);
        }
        if (it != zone_patches_.end() && zs[i].priority >= best_prio) {
          best_prio = zs[i].priority;
          target_patch_id = it->first;
          target_patch_field = it->second;
        }
      }
    }
    if (target_patch_field) {
      if (active_patch_zone_ != target_patch_id) {
        active_patch_zone_ = target_patch_id;
        core_->set_map(target_patch_field);
      }
    } else if (!active_patch_zone_.empty()) {
      active_patch_zone_.clear();
      core_->set_map(field_);
    }
  }
}

bool LocalizerPipeline::has_map() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return field_ != nullptr;
}

bool LocalizerPipeline::fine_mode() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return fine_on_;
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

PipelineDiagnostics LocalizerPipeline::diagnostics_snapshot(
  const CoreOutput * out) const
{
  PipelineDiagnostics diag;
  std::lock_guard<std::mutex> lk(state_mtx_);
  diag.state = core_->state();
  if (diag.state != LocState::UNINIT) {
    diag.map_to_odom = core_->map_to_odom();
  }
  diag.fine_on = fine_on_;
  diag.gyro_bias = core_->gyro_bias();
  if (global_worker_) {
    diag.worker_busy = global_worker_->is_busy();
    diag.worker_completed = global_worker_->completed_count();
    diag.worker_dropped = global_worker_->dropped_count();
  }
  if (blackbox_) {
    diag.blackbox_dumps = blackbox_->dump_count();
  }
  diag.total_faults = total_faults();
  diag.governor_enabled = (governor_ != nullptr);
  if (governor_) {
    diag.governor_status = governor_->last_status();
  }
  if (field_) {
    diag.map_hash = field_->map_hash();
  }
  diag.active_zones = active_zones_str_;
  diag.active_patch_zone = active_patch_zone_;
  diag.last_map_load_ok = last_map_load_ok_;
  diag.last_map_load_error = last_map_load_error_;

  if (out != nullptr && out->state != LocState::UNINIT) {
    diag.hypotheses.push_back(out->pose);
  }
  for (const auto & h : pending_hypotheses_) {
    diag.hypotheses.push_back(h);
  }
  for (const auto & h : global_alternates_) {
    diag.hypotheses.push_back(h);
  }
  const auto core_hyps = core_->hypothesis_poses();
  diag.hypotheses.insert(
    diag.hypotheses.end(), core_hyps.begin(), core_hyps.end());
  diag.calib = calib_monitor_.status();
  diag.match_cpu_ms = last_match_cpu_ms_;
  diag.global_cpu_ms =
    global_worker_ ? global_worker_->last_cpu_ms() : last_sync_global_cpu_ms_;
  diag.mapbuild_cpu_ms = last_mapbuild_cpu_ms_;
  return diag;
}


bool LocalizerPipeline::start_control_ipc(const std::string & socket_path, std::string & err)
{
  return control_ipc_.start(
    socket_path,
    [this](const std::string & req) {return handle_control_json(req);},
    err);
}

void LocalizerPipeline::stop_control_ipc()
{
  control_ipc_.stop();
}

bool LocalizerPipeline::start_recording(
  const std::string & out_path, std::string & err,
  std::size_t max_file_bytes, std::size_t max_rotated_files,
  bool compress_rotated)
{
  if (!recorder_.start(
      out_path, err, max_file_bytes, max_rotated_files, compress_rotated))
  {
    return false;
  }
  recorder_.record_meta("role", "localizer");
  recorder_.record_meta("format", "SLOCRAW1");
  const std::string mh = map_hash();
  if (!mh.empty()) {
    recorder_.record_meta("map_hash", mh);
  }
  return true;
}

void LocalizerPipeline::stop_recording()
{
  recorder_.stop();
}

void LocalizerPipeline::record_meta(const std::string & key, const std::string & value)
{
  recorder_.record_meta(key, value);
}

void LocalizerPipeline::report_external_fault(
  const FaultEvent & ev, bool trigger_blackbox_bundle)
{
  emit_fault(ev, trigger_blackbox_bundle);
}

std::string LocalizerPipeline::handle_control_json(const std::string & req_json)
{
  std::string cmd;
  if (!json_get_string(req_json, "cmd", cmd)) {
    return "{\"ok\":false,\"error\":\"missing cmd\"}";
  }
  if (cmd == "status") {
    const auto d = diagnostics_snapshot();
    const Pose2 p = pose();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(5)
        << "{\"ok\":true,\"state\":" << static_cast<int>(d.state)
        << ",\"pose\":[" << p.x << "," << p.y << "," << p.theta << "]"
        << ",\"fine_on\":" << (d.fine_on ? "true" : "false")
        << ",\"active_zones\":\"" << json_escape(d.active_zones) << "\""
        << ",\"active_patch_zone\":\"" << json_escape(d.active_patch_zone) << "\""
        << ",\"gyro_bias\":" << d.gyro_bias
        << ",\"match_cpu_ms\":" << d.match_cpu_ms
        << ",\"global_cpu_ms\":" << d.global_cpu_ms
        << ",\"worker_dropped\":" << d.worker_dropped
        << ",\"blackbox_dumps\":" << d.blackbox_dumps
        << ",\"total_faults\":" << d.total_faults
        << ",\"governor_enabled\":" << (d.governor_enabled ? "true" : "false")
        << ",\"governor_state\":\"" << gov::governor_state_name(d.governor_status.state)
        << "\",\"system_cpu_pct\":" << d.governor_status.system_cpu_pct
        << ",\"max_temp_c\":" << d.governor_status.max_temp_c
        << ",\"shed_level\":" << d.governor_status.shed_level
        << ",\"active_shedding\":"
        << ((cfg_.enable_active_shedding && d.governor_status.shed_level >= 2) ?
      "true" : "false")
        << ",\"iowait_pct\":" << d.governor_status.health.iowait_pct
        << ",\"cpu_freq_ratio\":" << d.governor_status.health.cpu_freq_ratio
        << ",\"psi_cpu10\":" << d.governor_status.health.psi_cpu_some10
        << ",\"psi_mem10\":" << d.governor_status.health.psi_mem_some10
        << ",\"psi_io10\":" << d.governor_status.health.psi_io_some10
        << ",\"mem_avail_mb\":" << d.governor_status.health.mem_available_mb
        << ",\"disk_free_mb\":" << d.governor_status.health.disk_free_mb
        << ",\"loadavg_1m\":" << d.governor_status.health.loadavg_1m
        << ",\"jitter_ms\":" << d.governor_status.health.wakeup_jitter_ms
        << ",\"d_state_count\":" << d.governor_status.health.d_state_count
        << ",\"external_captures\":" << d.governor_status.external_captures
        << ",\"recording\":" << (recorder_.is_recording() ? "true" : "false")
        << ",\"recorded_scans\":" << recorder_.recorded_scans()
        << ",\"recorded_results\":" << recorder_.recorded_results()
        << ",\"recorded_faults\":" << recorder_.recorded_faults()
        << ",\"recorder_dropped\":" << recorder_.dropped_records()
        << "}";
    return oss.str();
  }
  if (cmd == "set_param") {
    bool fine_v = false;
    if (json_get_bool(req_json, "fine_mode", fine_v)) {
      set_fine_mode(fine_v);
    }
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      double dv = 0.0;
      int iv = 0;
      bool bv = false;
      if (json_get_double(req_json, "jump_edge_thresh_m", dv)) {
        cfg_.filter.jump_edge_thresh_m = std::max(0.0, dv);
      }
      if (json_get_double(req_json, "max_grazing_angle_deg", dv)) {
        cfg_.filter.max_grazing_angle_deg = std::clamp(dv, 0.0, 89.5);
      }
      if (json_get_int(req_json, "scan_stack_frames", iv)) {
        cfg_.scan_stack_frames = std::clamp(iv, 1, 8);
      }
      if (json_get_bool(req_json, "use_intensity_frontend", bv)) {
        cfg_.core.use_intensity_frontend = bv;
      }
      if (json_get_double(req_json, "min_score", dv)) {
        cfg_.core.min_score = std::clamp(dv, 0.05, 0.99);
      }
      if (json_get_double(req_json, "min_inlier_ratio", dv)) {
        cfg_.core.min_inlier_ratio = std::clamp(dv, 0.05, 0.99);
      }
      sync_effective_config_locked();
    }
    return "{\"ok\":true}";
  }
  if (cmd == "register_patch") {
    std::string zone_id;
    std::string yaml_path;
    double sigma = 0.08;
    json_get_double(req_json, "sigma", sigma);
    if (!json_get_string(req_json, "zone", zone_id) ||
      !json_get_string(req_json, "yaml", yaml_path))
    {
      return "{\"ok\":false,\"error\":\"missing zone or yaml\"}";
    }
    if (!register_zone_patch_yaml(zone_id, yaml_path, sigma)) {
      return "{\"ok\":false,\"error\":\"failed to register patch\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "clear_patches") {
    clear_zone_patches();
    return "{\"ok\":true}";
  }
  if (cmd == "relocalize") {
    const bool ok = request_global(true, 0.0);
    return ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"relocalize rejected\"}";
  }
  if (cmd == "record_start") {
    std::string out_path;
    if (!json_get_string(req_json, "out", out_path)) {
      return "{\"ok\":false,\"error\":\"missing out\"}";
    }
    double max_mb = 0.0;
    int max_files = 5;
    json_get_double(req_json, "max_mb", max_mb);
    json_get_int(req_json, "max_files", max_files);
    const std::size_t max_bytes = (max_mb > 0.0) ?
      static_cast<std::size_t>(max_mb * 1024.0 * 1024.0) : 0u;
    std::string err;
    if (!start_recording(out_path, err, max_bytes, static_cast<std::size_t>(std::max(1, max_files)))) {
      return "{\"ok\":false,\"error\":\"" + json_escape(err) + "\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "record_stop") {
    stop_recording();
    return "{\"ok\":true}";
  }
  if (cmd == "faults") {
    return format_faults_json();
  }
  if (cmd == "sys_procs") {
    if (!governor_) {
      return "{\"ok\":true,\"governor_enabled\":false,\"top_cpu\":[],\"top_mem\":[]}";
    }
    bool refresh = false;
    (void)json_get_bool(req_json, "refresh", refresh);
    const gov::SystemProcessSnapshot snap = refresh ?
      governor_->capture_external_now("IPC_QUERY") :
      governor_->last_process_snapshot();
    const auto & h = snap.health;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "{\"ok\":true,\"governor_enabled\":true"
        << ",\"stamp_s\":" << snap.stamp_s
        << ",\"trigger_reason\":\"" << json_escape(snap.trigger_reason) << "\""
        << ",\"health\":{"
        << "\"system_cpu_pct\":" << h.system_cpu_pct
        << ",\"iowait_pct\":" << h.iowait_pct
        << ",\"max_temp_c\":" << h.max_temp_c
        << ",\"cpu_freq_ratio\":" << std::setprecision(3) << h.cpu_freq_ratio
        << std::setprecision(2)
        << ",\"psi_cpu10\":" << h.psi_cpu_some10
        << ",\"psi_mem10\":" << h.psi_mem_some10
        << ",\"psi_io10\":" << h.psi_io_some10
        << ",\"mem_avail_mb\":" << h.mem_available_mb
        << ",\"swap_used_mb\":" << h.swap_used_mb
        << ",\"disk_free_mb\":" << h.disk_free_mb
        << ",\"loadavg_1m\":" << h.loadavg_1m
        << ",\"wakeup_jitter_ms\":" << h.wakeup_jitter_ms
        << ",\"clock_jump_ms\":" << h.clock_jump_ms
        << ",\"d_state_count\":" << h.d_state_count
        << "},\"top_cpu\":[";
    for (std::size_t i = 0; i < snap.top_cpu.size(); ++i) {
      const auto & e = snap.top_cpu[i];
      if (i > 0u) {oss << ",";}
      oss << "{\"pid\":" << e.pid << ",\"tid\":" << e.tid
          << ",\"comm\":\"" << json_escape(e.comm) << "\""
          << ",\"cmdline\":\"" << json_escape(e.cmdline) << "\""
          << ",\"cpu_pct\":" << e.cpu_pct
          << ",\"rss_mb\":" << e.rss_mb
          << ",\"state\":\"" << e.state << "\"}";
    }
    oss << "],\"top_mem\":[";
    for (std::size_t i = 0; i < snap.top_mem.size(); ++i) {
      const auto & e = snap.top_mem[i];
      if (i > 0u) {oss << ",";}
      oss << "{\"pid\":" << e.pid
          << ",\"comm\":\"" << json_escape(e.comm) << "\""
          << ",\"cmdline\":\"" << json_escape(e.cmdline) << "\""
          << ",\"rss_mb\":" << e.rss_mb
          << ",\"cpu_pct\":" << e.cpu_pct
          << ",\"state\":\"" << e.state << "\"}";
    }
    oss << "]}";
    return oss.str();
  }
  if (cmd == "blackbox_trigger") {
    std::string detail;
    json_get_string(req_json, "detail", detail);
    trigger_blackbox(BlackboxTrigger::kExternalRequest, detail);
    return "{\"ok\":true}";
  }
  return "{\"ok\":false,\"error\":\"unknown cmd: " + json_escape(cmd) + "\"}";
}

void LocalizerPipeline::trigger_blackbox(BlackboxTrigger reason, const std::string & detail)
{
  double stamp_s = 0.0;
  std::shared_ptr<BlackboxRecorder> bb;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    stamp_s = active_scan_stamp_s_;
    bb = blackbox_;
  }
  if (!detail.empty()) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kInfo,
      FaultCode::kManualBlackboxTrigger, 0.0, 0.0, detail), false, BlackboxTrigger::kNone, true);
  }
  if (bb) {
    bb->trigger(stamp_s, reason);
  }
}

std::vector<FaultEvent> LocalizerPipeline::recent_faults(std::size_t max_count) const
{
  std::lock_guard<std::mutex> flk(fault_mtx_);
  std::vector<FaultEvent> out;
  if (recent_faults_.empty() || max_count == 0u) {
    return out;
  }
  const std::size_t n = std::min(max_count, recent_faults_.size());
  out.assign(recent_faults_.end() - static_cast<std::ptrdiff_t>(n), recent_faults_.end());
  return out;
}

std::uint64_t LocalizerPipeline::total_faults() const
{
  std::lock_guard<std::mutex> flk(fault_mtx_);
  return total_faults_;
}

void LocalizerPipeline::emit_fault(
  const FaultEvent & ev, bool trigger_blackbox_bundle,
  BlackboxTrigger trig, bool also_blackbox)
{
  if (ev.code == FaultCode::kNone) {
    return;
  }
  {
    std::lock_guard<std::mutex> flk(fault_mtx_);
    ++total_faults_;
    recent_faults_.push_back(ev);
    while (recent_faults_.size() > 256u) {
      recent_faults_.pop_front();
    }
  }
  if (recorder_.is_recording()) {
    recorder_.record_fault(ev);
  }
  if (also_blackbox && blackbox_) {
    blackbox_->record_fault(ev, trigger_blackbox_bundle, trig);
  }
}

void LocalizerPipeline::record_core_output_faults(
  double stamp_s, const CoreOutput & out, LocState prev_state)
{
  const std::uint32_t rf = out.diag.reject_flags;
  if ((rf & GateFlag::kInvalid) != 0u) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocGateInvalid, out.score, out.inlier_ratio, "matcher invalid/non-finite"),
      false, BlackboxTrigger::kNone, false);
  } else {
    if ((rf & GateFlag::kWallPhys) != 0u) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kLocGateWallPhys, out.diag.wall_visibility, out.score,
        "wall physical visibility contradiction"), false, BlackboxTrigger::kNone, false);
    }
    if ((rf & GateFlag::kInlier) != 0u) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateInlier, out.inlier_ratio, out.diag.raw_inlier,
        "inlier ratio below gate"), false, BlackboxTrigger::kNone, false);
    }
    if ((rf & GateFlag::kScore) != 0u) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateScore, out.score, out.diag.raw_score, "match score below gate"),
        false, BlackboxTrigger::kNone, false);
    }
    if ((rf & GateFlag::kCov) != 0u) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateCov, out.score, out.inlier_ratio, "match covariance ill-conditioned"),
        false, BlackboxTrigger::kNone, false);
    }
    if ((rf & GateFlag::kMahal) != 0u) {
      emit_fault(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateMahal, out.diag.mahal_dist, out.score,
        "mahalanobis distance exceeded gate"), false, BlackboxTrigger::kNone, false);
    }
  }
  if (out.diag.odom_jump) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kOdomJump, out.score, out.inlier_ratio, "odom step jump detected"),
      false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.odom_jump_fallback) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocOdomJumpFallback, out.score, out.inlier_ratio,
      "odom jump fallback to stationary prior"), false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.ekf_solve_failed) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocEkfSolveFailed, out.score, out.diag.mahal_dist,
      "EKF LDLT solve failed or non-finite"), false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.ekf_update_clamped) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kLocEkfUpdateClamped, out.score, out.inlier_ratio,
      "EKF pose update step clamped"), false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.gyro_bias_saturated) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kGyroBiasSaturated, out.score, out.inlier_ratio,
      "gyro bias hit clamp limit"), false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.kidnap_triggered) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocKidnapAnomalyTrigger, out.score, out.inlier_ratio,
      "sliding anomaly window triggered GLOBAL"), false, BlackboxTrigger::kNone, false);
  }
  if (out.diag.global_timeout_lost) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocGlobalTimeoutEscalatedLost, out.score, out.inlier_ratio,
      "GLOBAL timed out without recovery -> LOST"), false, BlackboxTrigger::kNone, false);
  }
  const bool initialized = prev_state != LocState::UNINIT;
  if (initialized && out.state == LocState::DEGRADED && prev_state != LocState::DEGRADED) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kLocEnterDegraded, static_cast<double>(out.reject_streak), out.score,
      "state transition -> DEGRADED"), false, BlackboxTrigger::kNone, false);
  } else if (initialized && out.state == LocState::LOST && prev_state != LocState::LOST) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocEnterLost, static_cast<double>(out.reject_streak), out.score,
      "state transition -> LOST"), false, BlackboxTrigger::kNone, false);
  } else if (initialized && out.state == LocState::GLOBAL && prev_state != LocState::GLOBAL) {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocEnterGlobal, static_cast<double>(out.reject_streak), out.score,
      "state transition -> GLOBAL"), false, BlackboxTrigger::kNone, false);
  }
  if (cfg_.blackbox.reject_streak_trigger > 0 &&
    out.reject_streak >= cfg_.blackbox.reject_streak_trigger)
  {
    emit_fault(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocRejectStreak, static_cast<double>(out.reject_streak),
      static_cast<double>(cfg_.blackbox.reject_streak_trigger),
      "reject streak threshold reached"), false, BlackboxTrigger::kNone, false);
  }
}

std::string LocalizerPipeline::format_faults_json() const
{
  const auto list = recent_faults(64u);
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"ok\":true,\"total_faults\":" << total_faults()
      << ",\"faults\":[";
  for (std::size_t i = 0; i < list.size(); ++i) {
    const auto & f = list[i];
    if (i > 0u) {oss << ",";}
    oss << "{\"stamp_s\":" << f.stamp_s
        << ",\"source\":\"" << fault_source_name(f.source) << "\""
        << ",\"severity\":\"" << fault_severity_name(f.severity) << "\""
        << ",\"code\":\"" << fault_code_name(f.code) << "\""
        << ",\"v1\":" << f.value1
        << ",\"v2\":" << f.value2
        << ",\"detail\":\"" << json_escape(f.detail_str()) << "\"}";
  }
  oss << "]}";
  return oss.str();
}

}  // namespace sloc
