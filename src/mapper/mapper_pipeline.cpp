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

#include "scan_slam/mapper/mapper_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include "scan_slam/common/thread_utils.hpp"

namespace sloc
{

MapperPipeline::MapperPipeline(MapperPipelineConfig cfg)
: cfg_(std::move(cfg)),
  core_(cfg_.core),
  loop_worker_(cfg_.loop_worker)
{
  if (!cfg_.control_socket_path.empty()) {
    std::string ipc_err;
    static_cast<void>(start_control_ipc(cfg_.control_socket_path, ipc_err));
  }
}

MapperPipeline::~MapperPipeline()
{
  stop_control_ipc();
  stop_recording();
  loop_worker_.invalidate();
}

void MapperPipeline::push_odom(
  double stamp_s, const Pose2 & odom_pose, double vx, double vy, double wz)
{
  std::lock_guard<std::mutex> lk(sensor_mtx_);
  odom_sync_.push(stamp_s, odom_pose, vx, vy, wz);
}

bool MapperPipeline::push_imu_gyro(double stamp_s, double wz)
{
  recorder_.record_imu(stamp_s, wz);
  if (!std::isfinite(stamp_s) || !std::isfinite(wz)) {
    return false;
  }
  std::lock_guard<std::mutex> lk(sensor_mtx_);
  imu_gyro_ring_.push_back({stamp_s, wz});
  while (imu_gyro_ring_.size() > 512u ||
    (!imu_gyro_ring_.empty() && (stamp_s - imu_gyro_ring_.front().stamp_s) > 2.0))
  {
    imu_gyro_ring_.pop_front();
  }
  if (!has_last_imu_) {
    has_last_imu_ = true;
    last_imu_stamp_s_ = stamp_s;
    last_imu_wz_ = wz;
    return true;
  }
  const double dt = stamp_s - last_imu_stamp_s_;
  last_imu_stamp_s_ = stamp_s;
  last_imu_wz_ = wz;
  if (dt <= 0.0 || dt > cfg_.max_imu_dt_s) {
    return false;
  }
  pending_imu_dyaw_ += wz * dt;
  pending_imu_dt_ += dt;
  return true;
}

int MapperPipeline::drain_and_apply_async_loops_locked()
{
  const auto results = loop_worker_.drain_results();
  if (results.empty()) {
    return 0;
  }
  const int applied = core_.applyAsyncLoopResults(results);
  if (applied > 0 && has_last_scan_odom_) {
    map_to_odom_ = core_.currentPose() * last_scan_odom_.inverse();
  }
  return applied;
}

MapperUpdate MapperPipeline::process_scan(
  double stamp_s,
  const Scan & scan,
  const std::vector<double> & rel_times_s)
{
  bool have_odom = false;
  Pose2 odom_at_scan{};
  {
    std::lock_guard<std::mutex> lk(sensor_mtx_);
    bool stale = false;
    double age_s = 0.0;
    if (odom_sync_.lookup(stamp_s, odom_at_scan, cfg_.odom_timeout_s, stale, age_s)) {
      have_odom = !stale;
    }
  }
  return process_scan_with_odom(stamp_s, scan, have_odom, odom_at_scan, rel_times_s);
}

MapperUpdate MapperPipeline::process_scan_with_odom(
  double stamp_s,
  const Scan & scan,
  bool have_odom,
  const Pose2 & odom_at_scan,
  const std::vector<double> & rel_times_s)
{
  if (recorder_.is_recording()) {
    recorder_.record_scan(stamp_s, have_odom ? odom_at_scan : Pose2{}, scan);
  }
  const ScopedThreadName scoped_name("smap_match");
  std::lock_guard<std::mutex> state_lk(state_mtx_);

  // 1. 消费上一批后台异步闭环结果
  const int async_applied = drain_and_apply_async_loops_locked();

  // 2. 在严格锁序 state_mtx_ -> sensor_mtx_ 下提取 IMU 增量及去畸变速度估计
  double imu_dyaw = 0.0;
  double imu_dt = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool have_twist = false;
  {
    std::lock_guard<std::mutex> sensor_lk(sensor_mtx_);
    imu_dyaw = pending_imu_dyaw_;
    imu_dt = pending_imu_dt_;
    pending_imu_dyaw_ = 0.0;
    pending_imu_dt_ = 0.0;
    imu_gyro_ring_.clear();
    if (!rel_times_s.empty() && rel_times_s.size() == scan.points.size()) {
      have_twist = odom_sync_.estimate_twist(stamp_s, vx, vy, wz);
      if (has_last_imu_ && std::abs(stamp_s - last_imu_stamp_s_) <= cfg_.max_imu_dt_s) {
        wz = last_imu_wz_ - core_.gyroBias();
      }
    }
  }
  if (imu_dt > 1e-6) {
    core_.onImuGyro(imu_dyaw / imu_dt, imu_dt);
  }

  // 3. 计算扫描间里程计增量；若 odom_sync_ 为空（纯 TF 路径），以相邻 TF 位姿差分补齐速度
  Pose2 odom_delta{};
  bool have_delta = false;
  if (have_odom) {
    if (has_last_scan_odom_) {
      odom_delta = last_scan_odom_.inverse() * odom_at_scan;
      have_delta = true;
      const double dt = stamp_s - last_scan_odom_stamp_s_;
      if (!have_twist && dt > 1e-4 && dt <= 1.0) {
        vx = odom_delta.x / dt;
        vy = odom_delta.y / dt;
        if (std::abs(wz) < 1e-9) {
          wz = odom_delta.theta / dt;
        }
      }
    }
    last_scan_odom_ = odom_at_scan;
    last_scan_odom_stamp_s_ = stamp_s;
    has_last_scan_odom_ = true;
  }

  std::vector<ImuGyroSample> imu_window;
  if (!rel_times_s.empty() && rel_times_s.size() == scan.points.size()) {
    std::lock_guard<std::mutex> lk(sensor_mtx_);
    if (imu_gyro_ring_.size() >= 2u) {
      imu_window.assign(imu_gyro_ring_.begin(), imu_gyro_ring_.end());
    }
  }
  Scan ct_deskewed;
  const bool used_ct =
    cfg_.core.use_continuous_time_frontend &&
    !rel_times_s.empty() && rel_times_s.size() == scan.points.size() &&
    core_.refineContinuousTimeScan(
      stamp_s, scan, rel_times_s, odom_delta, have_delta,
      vx, vy, wz, imu_window, ct_deskewed);
  const Scan active_scan = used_ct ?
    ct_deskewed :
    ((!rel_times_s.empty() && rel_times_s.size() == scan.points.size()) ?
    (!imu_window.empty() ?
      deskew_scan_with_imu(
        scan, rel_times_s, stamp_s, vx, vy, wz, core_.gyroBias(), imu_window) :
      deskew_scan(scan, rel_times_s, vx, vy, wz)) :
    scan);

  const ThreadCpuTimer match_cpu;
  MapperUpdate upd = core_.processScanWithDelta(stamp_s, active_scan, odom_delta, have_delta);
  last_match_cpu_ms_ = match_cpu.elapsed_ms();
  upd.new_loop_closures += async_applied;
  upd.total_loop_closures = static_cast<int>(core_.numLoopClosures());

  if (has_last_scan_odom_) {
    map_to_odom_ = core_.currentPose() * last_scan_odom_.inverse();
  }

  // 4. 派发新冻结子图后台 MapField 构建（FIFO 不丢弃）并按周期提交异步闭环快照
  if (cfg_.core.async_loop_closure) {
    for (auto & b : core_.takePendingSubmapBuilds()) {
      loop_worker_.enqueue_submap_build(std::move(b));
    }
  }
  if (upd.loop_check_due && upd.keyframe_id >= 0) {
    LoopJob job;
    if (core_.buildLoopJob(upd.keyframe_id, job, upd.global_loop_check_due)) {
      loop_worker_.submit(std::move(job));
    }
  }

  return upd;
}

bool MapperPipeline::wait_async_idle(int timeout_ms)
{
  const bool idle = loop_worker_.wait_idle(timeout_ms);
  std::lock_guard<std::mutex> lk(state_mtx_);
  (void)drain_and_apply_async_loops_locked();
  if (core_.numLoopClosures() > 0u) {
    (void)core_.optimizeGraph();
    if (has_last_scan_odom_) {
      map_to_odom_ = core_.currentPose() * last_scan_odom_.inverse();
    }
  }
  return idle;
}

bool MapperPipeline::finalize_and_keyframe_poses(
  std::vector<Pose2> & out_poses, int wait_timeout_ms)
{
  const bool idle = wait_async_idle(wait_timeout_ms);
  std::lock_guard<std::mutex> lk(state_mtx_);
  const std::size_t n = core_.numKeyframes();
  out_poses.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    out_poses[i] = core_.keyframePose(static_cast<int>(i));
  }
  return idle;
}

OccupancyGrid MapperPipeline::build_global_map() const
{
  std::uint64_t cur_ver = 0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    cur_ver = core_.mapVersion();
  }
  {
    std::lock_guard<std::mutex> clk(map_cache_mtx_);
    if (cur_ver != 0u && cached_map_version_ == cur_ver && !cached_global_map_.cells.empty()) {
      return cached_global_map_;
    }
  }

  GlobalMapSnapshot snap;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    snap = core_.captureGlobalMapSnapshot();
  }
  if (snap.slices.empty()) {
    return OccupancyGrid{};
  }

  const ThreadCpuTimer mapbuild_cpu;
  OccupancyGrid grid = MapperCore::buildGlobalMapFromSnapshot(snap);
  last_mapbuild_cpu_us_.store(
    static_cast<std::uint64_t>(std::max(0.0, mapbuild_cpu.elapsed_ms() * 1e3)),
    std::memory_order_release);
  {
    std::lock_guard<std::mutex> clk(map_cache_mtx_);
    if (snap.version >= cached_map_version_) {
      cached_map_version_ = snap.version;
      cached_global_map_ = grid;
    }
  }
  return grid;
}


OccupancyGrid MapperPipeline::build_roi_patch_map(
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, double margin_m) const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_.buildRoiPatchMap(min_x, max_x, min_y, max_y, resolution_m, margin_m);
}

bool MapperPipeline::save_roi_patch_map(
  const std::string & base_path,
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, std::string & err, double margin_m)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_.saveRoiPatchMapYaml(
    base_path, min_x, max_x, min_y, max_y, resolution_m, err, margin_m);
}

bool MapperPipeline::finalize_and_save_map(
  const std::string & base_path, std::string & err,
  int wait_timeout_ms, bool * async_idle_out)
{
  const bool idle = loop_worker_.wait_idle(wait_timeout_ms);
  if (async_idle_out != nullptr) {
    *async_idle_out = idle;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  (void)drain_and_apply_async_loops_locked();
  if (!idle) {
    err = "MapperPipeline::finalize_and_save_map: timed out waiting for pending async loop work";
    return false;
  }
  const bool ok = core_.saveMapYaml(base_path, err);
  if (ok && has_last_scan_odom_) {
    map_to_odom_ = core_.currentPose() * last_scan_odom_.inverse();
  }
  return ok;
}

bool MapperPipeline::save_session(
  const std::string & ssmap_path, std::string & err,
  int wait_timeout_ms, bool * async_idle_out)
{
  const bool idle = loop_worker_.wait_idle(wait_timeout_ms);
  if (async_idle_out != nullptr) {
    *async_idle_out = idle;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  (void)drain_and_apply_async_loops_locked();
  if (!idle) {
    err = "MapperPipeline::save_session: timed out waiting for pending async loop work";
    return false;
  }
  if (core_.numLoopClosures() > 0u) {
    (void)core_.optimizeGraph();
    if (has_last_scan_odom_) {
      map_to_odom_ = core_.currentPose() * last_scan_odom_.inverse();
    }
  }
  return core_.saveSession(ssmap_path, err);
}

bool MapperPipeline::load_session(
  const std::string & ssmap_path,
  std::string & err,
  const Pose2 & resume_pose_hint,
  bool has_resume_hint)
{
  loop_worker_.invalidate();
  std::lock_guard<std::mutex> state_lk(state_mtx_);
  std::lock_guard<std::mutex> sensor_lk(sensor_mtx_);
  odom_sync_.clear();
  has_last_imu_ = false;
  last_imu_stamp_s_ = 0.0;
  last_imu_wz_ = 0.0;
  pending_imu_dyaw_ = 0.0;
  pending_imu_dt_ = 0.0;
  has_last_scan_odom_ = false;
  last_scan_odom_ = Pose2{};
  last_match_cpu_ms_ = 0.0;
  last_mapbuild_cpu_us_.store(0u, std::memory_order_release);
  if (!core_.loadSession(ssmap_path, err, resume_pose_hint, has_resume_hint)) {
    map_to_odom_ = Pose2{};
    return false;
  }
  map_to_odom_ = core_.currentPose();
  return true;
}

void MapperPipeline::reset()
{
  loop_worker_.invalidate();
  std::lock_guard<std::mutex> state_lk(state_mtx_);
  std::lock_guard<std::mutex> sensor_lk(sensor_mtx_);
  odom_sync_.clear();
  has_last_imu_ = false;
  last_imu_stamp_s_ = 0.0;
  last_imu_wz_ = 0.0;
  pending_imu_dyaw_ = 0.0;
  pending_imu_dt_ = 0.0;
  has_last_scan_odom_ = false;
  last_scan_odom_stamp_s_ = 0.0;
  last_scan_odom_ = Pose2{};
  map_to_odom_ = Pose2{};
  last_match_cpu_ms_ = 0.0;
  last_mapbuild_cpu_us_.store(0u, std::memory_order_release);
  core_.reset();
  {
    std::lock_guard<std::mutex> clk(map_cache_mtx_);
    cached_map_version_ = 0u;
    cached_global_map_ = OccupancyGrid{};
  }
}

Pose2 MapperPipeline::pose() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_.currentPose();
}

Pose2 MapperPipeline::map_to_odom() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return map_to_odom_;
}

double MapperPipeline::gyro_bias() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return core_.gyroBias();
}

MapperPipelineDiagnostics MapperPipeline::diagnostics() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  MapperPipelineDiagnostics d;
  d.pose = core_.currentPose();
  d.map_to_odom = map_to_odom_;
  d.gyro_bias = core_.gyroBias();
  d.num_keyframes = core_.numKeyframes();
  d.num_finished_submaps = core_.numFinishedSubmaps();
  d.num_loop_closures = core_.numLoopClosures();
  d.num_global_loop_closures = core_.numGlobalLoopClosures();
  d.worker_busy = loop_worker_.is_busy();
  d.worker_completed = loop_worker_.completed_count();
  d.worker_dropped = loop_worker_.dropped_count();
  d.worker_found = loop_worker_.found_count();
  d.worker_global_found = loop_worker_.global_found_count();
  d.match_cpu_ms = last_match_cpu_ms_;
  d.loop_cpu_ms = loop_worker_.last_cpu_ms();
  d.mapbuild_cpu_ms =
    static_cast<double>(last_mapbuild_cpu_us_.load(std::memory_order_acquire)) * 1e-3;
  d.num_pruned_submaps = core_.numPrunedSubmaps();
  d.online_calib = core_.onlineCalibStatus();
  d.ct_time_offset_s = core_.continuousTimeOffsetS();
  d.intensity_diag = core_.intensityDiagnostics();
  return d;
}


bool MapperPipeline::start_control_ipc(const std::string & socket_path, std::string & err)
{
  return control_ipc_.start(
    socket_path,
    [this](const std::string & req) {return handle_control_json(req);},
    err);
}

void MapperPipeline::stop_control_ipc()
{
  control_ipc_.stop();
}

bool MapperPipeline::start_recording(const std::string & out_path, std::string & err)
{
  return recorder_.start(out_path, err);
}

void MapperPipeline::stop_recording()
{
  recorder_.stop();
}

std::string MapperPipeline::handle_control_json(const std::string & req_json)
{
  std::string cmd;
  if (!json_get_string(req_json, "cmd", cmd)) {
    return "{\"ok\":false,\"error\":\"missing cmd\"}";
  }
  if (cmd == "status") {
    const auto d = diagnostics();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(5)
        << "{\"ok\":true"
        << ",\"pose\":[" << d.pose.x << "," << d.pose.y << "," << d.pose.theta << "]"
        << ",\"num_keyframes\":" << d.num_keyframes
        << ",\"num_finished_submaps\":" << d.num_finished_submaps
        << ",\"num_loop_closures\":" << d.num_loop_closures
        << ",\"num_global_loop_closures\":" << d.num_global_loop_closures
        << ",\"worker_dropped\":" << d.worker_dropped
        << ",\"match_cpu_ms\":" << d.match_cpu_ms
        << ",\"loop_cpu_ms\":" << d.loop_cpu_ms
        << ",\"ct_time_offset_s\":" << d.ct_time_offset_s
        << ",\"intensity_diag\":{"
        << "\"frontend_eval_frames\":" << d.intensity_diag.frontend_eval_frames
        << ",\"frontend_accepted_frames\":" << d.intensity_diag.frontend_accepted_frames
        << ",\"frontend_multipeak_abstains\":" << d.intensity_diag.frontend_multipeak_abstains
        << ",\"frontend_total_ms\":" << d.intensity_diag.frontend_total_ms
        << ",\"loop_hints_evaluated\":" << d.intensity_diag.loop_hints_evaluated
        << ",\"loop_hints_blocked_by_obs\":" << d.intensity_diag.loop_hints_blocked_by_obs
        << ",\"loop_hints_accepted\":" << d.intensity_diag.loop_hints_accepted
        << ",\"loop_retrieval_total_ms\":" << d.intensity_diag.loop_retrieval_total_ms
        << "}"
        << ",\"recording\":" << (recorder_.is_recording() ? "true" : "false")
        << ",\"recorded_scans\":" << recorder_.recorded_scans()
        << "}";
    return oss.str();
  }
  if (cmd == "export_patch") {
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    double res = 0.02, margin = 1.0;
    std::string out_base;
    json_get_double(req_json, "res", res);
    json_get_double(req_json, "margin", margin);
    if (!json_get_double(req_json, "min_x", min_x) ||
      !json_get_double(req_json, "max_x", max_x) ||
      !json_get_double(req_json, "min_y", min_y) ||
      !json_get_double(req_json, "max_y", max_y) ||
      !json_get_string(req_json, "out", out_base))
    {
      return "{\"ok\":false,\"error\":\"missing roi bounds or out\"}";
    }
    std::string err;
    if (!save_roi_patch_map(out_base, min_x, max_x, min_y, max_y, res, err, margin)) {
      return "{\"ok\":false,\"error\":\"" + json_escape(err) + "\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "save_map") {
    std::string out_base;
    if (!json_get_string(req_json, "out", out_base)) {
      return "{\"ok\":false,\"error\":\"missing out\"}";
    }
    std::string err;
    if (!finalize_and_save_map(out_base, err)) {
      return "{\"ok\":false,\"error\":\"" + json_escape(err) + "\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "save_session") {
    std::string out_path;
    if (!json_get_string(req_json, "out", out_path)) {
      return "{\"ok\":false,\"error\":\"missing out\"}";
    }
    std::string err;
    if (!save_session(out_path, err)) {
      return "{\"ok\":false,\"error\":\"" + json_escape(err) + "\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "record_start") {
    std::string out_path;
    if (!json_get_string(req_json, "out", out_path)) {
      return "{\"ok\":false,\"error\":\"missing out\"}";
    }
    std::string err;
    if (!start_recording(out_path, err)) {
      return "{\"ok\":false,\"error\":\"" + json_escape(err) + "\"}";
    }
    return "{\"ok\":true}";
  }
  if (cmd == "record_stop") {
    stop_recording();
    return "{\"ok\":true}";
  }
  return "{\"ok\":false,\"error\":\"unknown cmd: " + json_escape(cmd) + "\"}";
}

}  // namespace sloc
