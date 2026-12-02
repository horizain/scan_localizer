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

#include "scan_slam/localizer/blackbox_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <utility>

#include "scan_slam/common/logging.hpp"
#include "scan_slam/common/thread_utils.hpp"
#include "scan_slam/common/version.hpp"

namespace sloc
{
namespace
{

constexpr char kMagic[8] = {'S', 'L', 'O', 'C', 'B', 'B', '0', '1'};
constexpr std::uint32_t kFormatVersionV1 = 1u;
constexpr std::uint32_t kFormatVersionV2 = 2u;
constexpr std::uint32_t kMaxBundleOdoms = 200000u;
constexpr std::uint32_t kMaxBundleScans = 50000u;
constexpr std::uint32_t kMaxBundleFaults = 10000u;
constexpr std::size_t kMaxPendingJournalFaults = 2048u;

template<typename T>
void write_pod(std::ostream & os, const T & val)
{
  os.write(reinterpret_cast<const char *>(&val), sizeof(T));
}

template<typename T>
bool read_pod(std::istream & is, T & val)
{
  is.read(reinterpret_cast<char *>(&val), sizeof(T));
  return is.good();
}

double json_safe(double v)
{
  return std::isfinite(v) ? v : 0.0;
}

std::string sanitize_json_str(const std::string & s)
{
  std::string out;
  out.reserve(s.size());
  for (char c : s) {
    if (c == '"' || c == '\\') {out.push_back('\\');}
    if (static_cast<unsigned char>(c) >= 0x20u) {out.push_back(c);}
  }
  return out;
}

const char * loc_state_name(LocState st)
{
  switch (st) {
    case LocState::UNINIT: return "UNINIT";
    case LocState::TRACKING: return "TRACKING";
    case LocState::DEGRADED: return "DEGRADED";
    case LocState::LOST: return "LOST";
    case LocState::GLOBAL: return "GLOBAL";
  }
  return "UNKNOWN";
}

void pack_scan_points(const Scan & scan, PackedScanRecord & rec)
{
  rec.num_points = 0;
  const std::size_t n = scan.points.size();
  if (n == 0) {
    return;
  }
  const std::size_t stride = std::max<std::size_t>(
    1u, (n + PackedScanRecord::kMaxPoints - 1u) / PackedScanRecord::kMaxPoints);
  std::uint16_t out_n = 0;
  for (std::size_t i = 0; i < n && out_n < PackedScanRecord::kMaxPoints; i += stride) {
    const auto & pt = scan.points[i];
    if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) {
      continue;
    }
    rec.xy[static_cast<std::size_t>(out_n) * 2u] = static_cast<float>(pt.x());
    rec.xy[static_cast<std::size_t>(out_n) * 2u + 1u] = static_cast<float>(pt.y());
    ++out_n;
  }
  rec.num_points = out_n;
}

}  // namespace

const char * blackbox_trigger_name(BlackboxTrigger reason)
{
  switch (reason) {
    case BlackboxTrigger::kNone: return "NONE";
    case BlackboxTrigger::kEnterGlobal: return "ENTER_GLOBAL";
    case BlackboxTrigger::kEnterLost: return "ENTER_LOST";
    case BlackboxTrigger::kWallPhysReject: return "WALL_PHYS_REJECT";
    case BlackboxTrigger::kRejectStreak: return "REJECT_STREAK";
    case BlackboxTrigger::kExternalRequest: return "EXTERNAL_REQUEST";
    case BlackboxTrigger::kGlobalCheckpoint: return "GLOBAL_CHECKPOINT";
    case BlackboxTrigger::kEnterDegraded: return "ENTER_DEGRADED";
    case BlackboxTrigger::kSensorAnomaly: return "SENSOR_ANOMALY";
    case BlackboxTrigger::kCalibAlarm: return "CALIB_ALARM";
    case BlackboxTrigger::kGlobalFailure: return "GLOBAL_FAILURE";
    case BlackboxTrigger::kMapMatchFailure: return "MAP_MATCH_FAILURE";
    case BlackboxTrigger::kMapWriteGuard: return "MAP_WRITE_GUARD";
    case BlackboxTrigger::kMapLoopAnomaly: return "MAP_LOOP_ANOMALY";
    case BlackboxTrigger::kIoOrSystemError: return "IO_OR_SYSTEM_ERROR";
  }
  return "UNKNOWN";
}

BlackboxTrigger default_trigger_for_fault(FaultCode code)
{
  switch (code) {
    case FaultCode::kEmptyOrInvalidScan:
    case FaultCode::kTimestampRollback:
    case FaultCode::kOdomUnavailable:
    case FaultCode::kOdomStale:
    case FaultCode::kOdomJump:
    case FaultCode::kImuNonFinite:
    case FaultCode::kImuDtRejected:
    case FaultCode::kGyroBiasSaturated:
    case FaultCode::kLocOdomJumpFallback:
      return BlackboxTrigger::kSensorAnomaly;
    case FaultCode::kCalibOdomScaleDrift:
    case FaultCode::kCalibExtrinsicLoosened:
      return BlackboxTrigger::kCalibAlarm;
    case FaultCode::kLocGateWallPhys:
      return BlackboxTrigger::kWallPhysReject;
    case FaultCode::kLocRejectStreak:
      return BlackboxTrigger::kRejectStreak;
    case FaultCode::kLocEnterDegraded:
      return BlackboxTrigger::kEnterDegraded;
    case FaultCode::kLocEnterLost:
    case FaultCode::kLocGlobalTimeoutEscalatedLost:
      return BlackboxTrigger::kEnterLost;
    case FaultCode::kLocEnterGlobal:
    case FaultCode::kLocKidnapAnomalyTrigger:
      return BlackboxTrigger::kEnterGlobal;
    case FaultCode::kLocGlobalSearchFailed:
    case FaultCode::kLocGlobalSearchTimeout:
    case FaultCode::kLocGlobalWorkerDropped:
      return BlackboxTrigger::kGlobalFailure;
    case FaultCode::kMapMatchFailed:
    case FaultCode::kMapMatchLowScore:
    case FaultCode::kMapMatchLowInlier:
    case FaultCode::kMapMatchLowOverlap:
    case FaultCode::kMapMatchFailureStreak:
    case FaultCode::kMapAnomalousRotJump:
    case FaultCode::kMapPriorFusionSolveFailed:
    case FaultCode::kMapContinuousTimeFailed:
      return BlackboxTrigger::kMapMatchFailure;
    case FaultCode::kMapRapidTurnWriteGuard:
    case FaultCode::kMapWriteBlocked:
      return BlackboxTrigger::kMapWriteGuard;
    case FaultCode::kMapIntensityMultipeakAbstain:
    case FaultCode::kMapIntensityLoopBlockedByObs:
    case FaultCode::kMapLocalLoopPcmRejected:
    case FaultCode::kMapGlobalLoopConsistencyRejected:
    case FaultCode::kMapLoopWorkerDropped:
    case FaultCode::kMapPoseGraphNotConverged:
      return BlackboxTrigger::kMapLoopAnomaly;
    default:
      return BlackboxTrigger::kIoOrSystemError;
  }
}

Scan unpack_scan(const PackedScanRecord & rec)
{
  Scan scan;
  const std::size_t n = std::min<std::size_t>(rec.num_points, PackedScanRecord::kMaxPoints);
  scan.points.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    scan.points.emplace_back(
      static_cast<double>(rec.xy[i * 2u]),
      static_cast<double>(rec.xy[i * 2u + 1u]));
  }
  return scan;
}

bool save_blackbox_bundle(const std::string & path, const BlackboxBundle & bundle)
{
  std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
  if (!ofs.is_open()) {
    return false;
  }
  ofs.write(kMagic, sizeof(kMagic));
  write_pod(ofs, kFormatVersionV2);
  write_pod(ofs, bundle.trigger_stamp_s);
  const std::uint8_t reason_u8 = static_cast<std::uint8_t>(bundle.reason);
  write_pod(ofs, reason_u8);
  const std::uint32_t n_odoms = static_cast<std::uint32_t>(bundle.odoms.size());
  const std::uint32_t n_scans = static_cast<std::uint32_t>(bundle.scans.size());
  write_pod(ofs, n_odoms);
  write_pod(ofs, n_scans);

  for (const auto & od : bundle.odoms) {
    write_pod(ofs, od.stamp_s);
    write_pod(ofs, od.odom_pose.x);
    write_pod(ofs, od.odom_pose.y);
    write_pod(ofs, od.odom_pose.theta);
    write_pod(ofs, od.imu_yaw);
    const std::uint8_t has_imu_u8 = od.has_imu ? 1u : 0u;
    write_pod(ofs, has_imu_u8);
  }

  for (const auto & sc : bundle.scans) {
    write_pod(ofs, sc.stamp_s);
    write_pod(ofs, sc.out_pose.x);
    write_pod(ofs, sc.out_pose.y);
    write_pod(ofs, sc.out_pose.theta);
    const std::uint8_t st_u8 = static_cast<std::uint8_t>(sc.state);
    const std::uint8_t acc_u8 = sc.accepted ? 1u : 0u;
    write_pod(ofs, st_u8);
    write_pod(ofs, acc_u8);
    write_pod(ofs, sc.score);
    write_pod(ofs, sc.inlier_ratio);
    const std::int32_t streak_i32 = static_cast<std::int32_t>(sc.reject_streak);
    write_pod(ofs, streak_i32);
    write_pod(ofs, sc.diag.reject_flags);
    write_pod(ofs, sc.diag.raw_score);
    write_pod(ofs, sc.diag.raw_inlier);
    write_pod(ofs, sc.diag.wall_visibility);
    write_pod(ofs, sc.diag.frontier_visibility);
    write_pod(ofs, sc.diag.short_ratio);
    write_pod(ofs, sc.diag.frontier_ratio);
    write_pod(ofs, sc.diag.mahal_dist);
    const std::uint16_t npts = static_cast<std::uint16_t>(
      std::min<std::size_t>(sc.num_points, PackedScanRecord::kMaxPoints));
    write_pod(ofs, npts);
    if (npts > 0) {
      ofs.write(
        reinterpret_cast<const char *>(sc.xy.data()),
        static_cast<std::streamsize>(static_cast<std::size_t>(npts) * 2u * sizeof(float)));
    }
  }

  const std::uint32_t n_faults = static_cast<std::uint32_t>(
    std::min<std::size_t>(bundle.faults.size(), kMaxBundleFaults));
  write_pod(ofs, n_faults);
  for (std::uint32_t i = 0; i < n_faults; ++i) {
    const auto & f = bundle.faults[i];
    write_pod(ofs, f.stamp_s);
    const std::uint8_t src_u8 = static_cast<std::uint8_t>(f.source);
    const std::uint8_t sev_u8 = static_cast<std::uint8_t>(f.severity);
    const std::uint16_t code_u16 = static_cast<std::uint16_t>(f.code);
    write_pod(ofs, src_u8);
    write_pod(ofs, sev_u8);
    write_pod(ofs, code_u16);
    write_pod(ofs, f.value1);
    write_pod(ofs, f.value2);
    const std::string det = f.detail_str();
    const std::uint16_t dlen = static_cast<std::uint16_t>(
      std::min<std::size_t>(det.size(), FaultEvent::kDetailLen - 1u));
    write_pod(ofs, dlen);
    if (dlen > 0) {
      ofs.write(det.data(), static_cast<std::streamsize>(dlen));
    }
  }

  ofs.flush();
  return ofs.good();
}

bool load_blackbox_bundle(const std::string & path, BlackboxBundle & out_bundle)
{
  out_bundle = BlackboxBundle{};
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }
  char magic[8] = {};
  ifs.read(magic, sizeof(magic));
  if (!ifs.good() || std::memcmp(magic, kMagic, sizeof(kMagic)) != 0) {
    return false;
  }
  std::uint32_t version = 0;
  if (!read_pod(ifs, version) ||
    (version != kFormatVersionV1 && version != kFormatVersionV2))
  {
    return false;
  }
  std::uint8_t reason_u8 = 0;
  std::uint32_t n_odoms = 0;
  std::uint32_t n_scans = 0;
  if (!read_pod(ifs, out_bundle.trigger_stamp_s) ||
    !read_pod(ifs, reason_u8) ||
    !read_pod(ifs, n_odoms) ||
    !read_pod(ifs, n_scans))
  {
    return false;
  }
  if (!std::isfinite(out_bundle.trigger_stamp_s) ||
    reason_u8 > static_cast<std::uint8_t>(BlackboxTrigger::kIoOrSystemError) ||
    n_odoms > kMaxBundleOdoms || n_scans > kMaxBundleScans)
  {
    log_message(
      LogLevel::kWarn, "BlackboxRecorder",
      "load_blackbox_bundle rejected invalid header in: " + path);
    return false;
  }
  out_bundle.reason = static_cast<BlackboxTrigger>(reason_u8);

  out_bundle.odoms.resize(n_odoms);
  for (std::uint32_t i = 0; i < n_odoms; ++i) {
    auto & od = out_bundle.odoms[i];
    std::uint8_t has_imu_u8 = 0;
    if (!read_pod(ifs, od.stamp_s) ||
      !read_pod(ifs, od.odom_pose.x) ||
      !read_pod(ifs, od.odom_pose.y) ||
      !read_pod(ifs, od.odom_pose.theta) ||
      !read_pod(ifs, od.imu_yaw) ||
      !read_pod(ifs, has_imu_u8))
    {
      return false;
    }
    if (!std::isfinite(od.stamp_s) || !std::isfinite(od.odom_pose.x) ||
      !std::isfinite(od.odom_pose.y) || !std::isfinite(od.odom_pose.theta))
    {
      log_message(
        LogLevel::kWarn, "BlackboxRecorder",
        "load_blackbox_bundle rejected non-finite odom record in: " + path);
      return false;
    }
    od.has_imu = (has_imu_u8 != 0u);
  }

  out_bundle.scans.resize(n_scans);
  for (std::uint32_t i = 0; i < n_scans; ++i) {
    auto & sc = out_bundle.scans[i];
    std::uint8_t st_u8 = 0;
    std::uint8_t acc_u8 = 0;
    std::int32_t streak_i32 = 0;
    std::uint16_t npts = 0;
    if (!read_pod(ifs, sc.stamp_s) ||
      !read_pod(ifs, sc.out_pose.x) ||
      !read_pod(ifs, sc.out_pose.y) ||
      !read_pod(ifs, sc.out_pose.theta) ||
      !read_pod(ifs, st_u8) ||
      !read_pod(ifs, acc_u8) ||
      !read_pod(ifs, sc.score) ||
      !read_pod(ifs, sc.inlier_ratio) ||
      !read_pod(ifs, streak_i32) ||
      !read_pod(ifs, sc.diag.reject_flags) ||
      !read_pod(ifs, sc.diag.raw_score) ||
      !read_pod(ifs, sc.diag.raw_inlier) ||
      !read_pod(ifs, sc.diag.wall_visibility) ||
      !read_pod(ifs, sc.diag.frontier_visibility) ||
      !read_pod(ifs, sc.diag.short_ratio) ||
      !read_pod(ifs, sc.diag.frontier_ratio) ||
      !read_pod(ifs, sc.diag.mahal_dist) ||
      !read_pod(ifs, npts))
    {
      return false;
    }
    if (npts > PackedScanRecord::kMaxPoints ||
      st_u8 > static_cast<std::uint8_t>(LocState::GLOBAL) ||
      !std::isfinite(sc.stamp_s) || !std::isfinite(sc.out_pose.x) ||
      !std::isfinite(sc.out_pose.y) || !std::isfinite(sc.out_pose.theta))
    {
      log_message(
        LogLevel::kWarn, "BlackboxRecorder",
        "load_blackbox_bundle rejected corrupt scan record in: " + path);
      return false;
    }
    sc.state = static_cast<LocState>(st_u8);
    sc.accepted = (acc_u8 != 0u);
    sc.reject_streak = static_cast<int>(streak_i32);
    sc.num_points = npts;
    if (npts > 0) {
      ifs.read(
        reinterpret_cast<char *>(sc.xy.data()),
        static_cast<std::streamsize>(static_cast<std::size_t>(npts) * 2u * sizeof(float)));
      if (!ifs.good()) {
        return false;
      }
    }
  }

  if (version >= kFormatVersionV2) {
    std::uint32_t n_faults = 0;
    if (!read_pod(ifs, n_faults) || n_faults > kMaxBundleFaults) {
      log_message(
        LogLevel::kWarn, "BlackboxRecorder",
        "load_blackbox_bundle rejected invalid fault count in: " + path);
      return false;
    }
    out_bundle.faults.resize(n_faults);
    for (std::uint32_t i = 0; i < n_faults; ++i) {
      auto & f = out_bundle.faults[i];
      std::uint8_t src_u8 = 0;
      std::uint8_t sev_u8 = 0;
      std::uint16_t code_u16 = 0;
      std::uint16_t dlen = 0;
      if (!read_pod(ifs, f.stamp_s) ||
        !read_pod(ifs, src_u8) ||
        !read_pod(ifs, sev_u8) ||
        !read_pod(ifs, code_u16) ||
        !read_pod(ifs, f.value1) ||
        !read_pod(ifs, f.value2) ||
        !read_pod(ifs, dlen))
      {
        return false;
      }
      if (!std::isfinite(f.stamp_s) ||
        src_u8 > static_cast<std::uint8_t>(FaultSource::kMapper) ||
        sev_u8 > static_cast<std::uint8_t>(FaultSeverity::kCritical) ||
        dlen >= FaultEvent::kDetailLen)
      {
        log_message(
          LogLevel::kWarn, "BlackboxRecorder",
          "load_blackbox_bundle rejected corrupt fault record in: " + path);
        return false;
      }
      f.source = static_cast<FaultSource>(src_u8);
      f.severity = static_cast<FaultSeverity>(sev_u8);
      f.code = static_cast<FaultCode>(code_u16);
      f.detail.fill('\0');
      if (dlen > 0) {
        ifs.read(f.detail.data(), static_cast<std::streamsize>(dlen));
        if (!ifs.good()) {
          return false;
        }
        f.detail[dlen] = '\0';
      }
    }
  }
  return true;
}

BlackboxRecorder::BlackboxRecorder(BlackboxConfig cfg)
: cfg_(std::move(cfg)), role_(cfg_.role)
{
  const double total_s = std::max(1.0, cfg_.pre_seconds + cfg_.post_seconds);
  const std::size_t scan_cap = std::max<std::size_t>(
    16u, static_cast<std::size_t>(std::ceil(total_s * std::max(1.0, cfg_.scan_hz))) + 8u);
  const std::size_t odom_cap = std::max<std::size_t>(
    32u, static_cast<std::size_t>(std::ceil(total_s * std::max(1.0, cfg_.odom_hz))) + 16u);
  const std::size_t fault_cap = std::max<std::size_t>(32u, cfg_.fault_ring_capacity);
  scan_ring_.resize(scan_cap);
  odom_ring_.resize(odom_cap);
  fault_ring_.resize(fault_cap);
  pending_job_.scans.reserve(scan_cap);
  pending_job_.odoms.reserve(odom_cap);
  pending_job_.faults.reserve(fault_cap);

  if (cfg_.enabled) {
    writer_thread_ = std::thread(&BlackboxRecorder::writer_loop, this);
  }
}

BlackboxRecorder::~BlackboxRecorder()
{
  if (cfg_.enabled) {
    flush_and_wait(true);
  }
  {
    std::lock_guard<std::mutex> lk(job_mtx_);
    stop_writer_ = true;
  }
  job_cv_.notify_all();
  if (writer_thread_.joinable()) {
    writer_thread_.join();
  }
}

void BlackboxRecorder::push_fault_locked(const FaultEvent & ev)
{
  if (ev.code == FaultCode::kNone || fault_ring_.empty()) {
    return;
  }
  fault_ring_[fault_head_] = ev;
  fault_head_ = (fault_head_ + 1u) % fault_ring_.size();
  if (fault_count_in_ring_ < fault_ring_.size()) {
    ++fault_count_in_ring_;
  }
  fault_count_.fetch_add(1u, std::memory_order_release);

  if (cfg_.enable_fault_journal) {
    bool notify = false;
    {
      std::lock_guard<std::mutex> lk(job_mtx_);
      if (pending_fault_journal_.size() < kMaxPendingJournalFaults) {
        pending_fault_journal_.push_back(ev);
        notify = true;
      }
    }
    if (notify) {
      job_cv_.notify_one();
    }
  }
}

void BlackboxRecorder::record_fault(
  const FaultEvent & ev, bool trigger_bundle, BlackboxTrigger override_reason)
{
  if (!cfg_.enabled || ev.code == FaultCode::kNone) {
    return;
  }
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  push_fault_locked(ev);
  if (trigger_bundle) {
    const BlackboxTrigger trig = (override_reason != BlackboxTrigger::kNone) ?
      override_reason : default_trigger_for_fault(ev.code);
    const double trig_s = (ev.stamp_s > 0.0) ? ev.stamp_s :
      (last_scan_stamp_s_ > -1e17 ? last_scan_stamp_s_ : 0.0);
    start_capture(trig_s, trig);
    if (capturing_post_ && cfg_.post_seconds <= 0.0) {
      dispatch_snapshot();
    }
  }
}

void BlackboxRecorder::record_odom(
  double stamp_s, const Pose2 & odom_pose, double imu_yaw, bool has_imu)
{
  if (!cfg_.enabled) {
    return;
  }
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  if (odom_ring_.empty()) {
    return;
  }
  auto & slot = odom_ring_[odom_head_];
  slot.stamp_s = stamp_s;
  slot.odom_pose = odom_pose;
  slot.imu_yaw = imu_yaw;
  slot.has_imu = has_imu;
  odom_head_ = (odom_head_ + 1u) % odom_ring_.size();
  if (odom_count_ < odom_ring_.size()) {
    ++odom_count_;
  }
}

void BlackboxRecorder::record_scan(
  double stamp_s, const Scan & scan, const CoreOutput & out)
{
  if (!cfg_.enabled) {
    return;
  }
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  if (scan_ring_.empty()) {
    return;
  }
  if (last_scan_stamp_s_ > -1e17 && stamp_s < last_scan_stamp_s_) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kTimestampRollback, stamp_s, last_scan_stamp_s_,
      "scan timestamp rolled back"));
  }
  last_scan_stamp_s_ = stamp_s;

  auto & slot = scan_ring_[scan_head_];
  slot.stamp_s = stamp_s;
  slot.out_pose = out.pose;
  slot.state = out.state;
  slot.accepted = out.accepted;
  slot.score = out.score;
  slot.inlier_ratio = out.inlier_ratio;
  slot.reject_streak = out.reject_streak;
  slot.diag = out.diag;
  pack_scan_points(scan, slot);

  scan_head_ = (scan_head_ + 1u) % scan_ring_.size();
  if (scan_count_ < scan_ring_.size()) {
    ++scan_count_;
  }

  // 全量记录本帧定位核心可识别的每一类门控/求解/状态异常（不丢错）
  const std::uint32_t rf = out.diag.reject_flags;
  if ((rf & GateFlag::kInvalid) != 0u) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocGateInvalid, out.score, out.inlier_ratio, "matcher invalid/non-finite"));
  } else {
    if ((rf & GateFlag::kWallPhys) != 0u) {
      push_fault_locked(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
        FaultCode::kLocGateWallPhys, out.diag.wall_visibility, out.score,
        "wall physical visibility contradiction"));
    }
    if ((rf & GateFlag::kInlier) != 0u) {
      push_fault_locked(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateInlier, out.inlier_ratio, out.diag.raw_inlier,
        "inlier ratio below gate"));
    }
    if ((rf & GateFlag::kScore) != 0u) {
      push_fault_locked(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateScore, out.score, out.diag.raw_score, "match score below gate"));
    }
    if ((rf & GateFlag::kCov) != 0u) {
      push_fault_locked(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateCov, out.score, out.inlier_ratio, "match covariance ill-conditioned"));
    }
    if ((rf & GateFlag::kMahal) != 0u) {
      push_fault_locked(make_fault(
        stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
        FaultCode::kLocGateMahal, out.diag.mahal_dist, out.score,
        "mahalanobis distance exceeded gate"));
    }
  }
  if (out.diag.odom_jump) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kOdomJump, out.score, out.inlier_ratio, "odom step jump detected"));
  }
  if (out.diag.odom_jump_fallback) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocOdomJumpFallback, out.score, out.inlier_ratio,
      "odom jump fallback to stationary prior"));
  }
  if (out.diag.ekf_solve_failed) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocEkfSolveFailed, out.score, out.diag.mahal_dist,
      "EKF LDLT solve failed or non-finite"));
  }
  if (out.diag.ekf_update_clamped) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kLocEkfUpdateClamped, out.score, out.inlier_ratio,
      "EKF pose update step clamped"));
  }
  if (out.diag.gyro_bias_saturated) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kGyroBiasSaturated, out.score, out.inlier_ratio,
      "gyro bias hit clamp limit"));
  }
  if (out.diag.kidnap_triggered) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocKidnapAnomalyTrigger, out.score, out.inlier_ratio,
      "sliding anomaly window triggered GLOBAL"));
  }
  if (out.diag.global_timeout_lost) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocGlobalTimeoutEscalatedLost, out.score, out.inlier_ratio,
      "GLOBAL timed out without recovery -> LOST"));
  }

  const bool initialized = prev_state_ != LocState::UNINIT;
  if (initialized && out.state == LocState::DEGRADED && prev_state_ != LocState::DEGRADED) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kWarn,
      FaultCode::kLocEnterDegraded, static_cast<double>(out.reject_streak), out.score,
      "state transition -> DEGRADED"));
  } else if (initialized && out.state == LocState::LOST && prev_state_ != LocState::LOST) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kCritical,
      FaultCode::kLocEnterLost, static_cast<double>(out.reject_streak), out.score,
      "state transition -> LOST"));
  } else if (initialized && out.state == LocState::GLOBAL && prev_state_ != LocState::GLOBAL) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocEnterGlobal, static_cast<double>(out.reject_streak), out.score,
      "state transition -> GLOBAL"));
  }

  const bool streak_hit = cfg_.reject_streak_trigger > 0 &&
    out.reject_streak >= cfg_.reject_streak_trigger;
  if (streak_hit) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kLocalizer, FaultSeverity::kError,
      FaultCode::kLocRejectStreak, static_cast<double>(out.reject_streak),
      static_cast<double>(cfg_.reject_streak_trigger), "reject streak threshold reached"));
  }

  // 时间回拨（如重播 rosbag 或时钟跳变）防护：先重置后窗状态机与冷却锚点，防止永久卡死
  if (capturing_post_ && stamp_s < trigger_stamp_s_) {
    capturing_post_ = false;
    last_dump_stamp_s_ = -1e18;
  }

  // 自动监测事故包触发条件（仅在非后窗捕获且过冷却期时生效）
  if (!capturing_post_) {
    const bool wall_phys_hit =
      (out.diag.reject_flags & GateFlag::kInvalid) == 0u &&
      (out.diag.reject_flags & GateFlag::kWallPhys) != 0u;
    BlackboxTrigger auto_reason = BlackboxTrigger::kNone;
    if (initialized && out.state == LocState::GLOBAL && prev_state_ != LocState::GLOBAL) {
      auto_reason = BlackboxTrigger::kEnterGlobal;
    } else if (initialized && out.state == LocState::LOST && prev_state_ != LocState::LOST) {
      auto_reason = BlackboxTrigger::kEnterLost;
    } else if (wall_phys_hit) {
      auto_reason = BlackboxTrigger::kWallPhysReject;
    } else if (streak_hit) {
      auto_reason = BlackboxTrigger::kRejectStreak;
    } else if (cfg_.trigger_on_degraded && initialized &&
      out.state == LocState::DEGRADED && prev_state_ != LocState::DEGRADED)
    {
      auto_reason = BlackboxTrigger::kEnterDegraded;
    } else if (out.diag.ekf_solve_failed) {
      auto_reason = BlackboxTrigger::kIoOrSystemError;
    } else if (out.diag.odom_jump_fallback) {
      auto_reason = BlackboxTrigger::kSensorAnomaly;
    }
    if (auto_reason != BlackboxTrigger::kNone) {
      start_capture(stamp_s, auto_reason);
    }
  }
  prev_state_ = out.state;

  // 若正处于后窗捕获阶段，录满 post_seconds 后立刻异步切分落盘
  if (capturing_post_ && (stamp_s - trigger_stamp_s_) >= cfg_.post_seconds) {
    dispatch_snapshot();
  }
}

void BlackboxRecorder::record_mapper_scan(
  double stamp_s, const Scan & scan, const Pose2 & pose,
  bool match_accepted, double match_score, double match_inlier_ratio,
  double known_overlap_ratio, int consecutive_failures,
  std::uint32_t mapper_fault_flags, bool map_write_allowed)
{
  if (!cfg_.enabled) {
    return;
  }
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  if (scan_ring_.empty()) {
    return;
  }
  if (last_scan_stamp_s_ > -1e17 && stamp_s < last_scan_stamp_s_) {
    push_fault_locked(make_fault(
      stamp_s, FaultSource::kMapper, FaultSeverity::kWarn,
      FaultCode::kTimestampRollback, stamp_s, last_scan_stamp_s_,
      "mapper scan timestamp rolled back"));
  }
  last_scan_stamp_s_ = stamp_s;

  auto & slot = scan_ring_[scan_head_];
  slot.stamp_s = stamp_s;
  slot.out_pose = pose;
  slot.state = map_write_allowed ? LocState::TRACKING :
    (match_accepted ? LocState::DEGRADED : LocState::LOST);
  slot.accepted = match_accepted;
  slot.score = match_score;
  slot.inlier_ratio = match_inlier_ratio;
  slot.reject_streak = consecutive_failures;
  slot.diag = FrameDiagnostics{};
  slot.diag.reject_flags = mapper_fault_flags;
  slot.diag.raw_score = match_score;
  slot.diag.raw_inlier = match_inlier_ratio;
  slot.diag.wall_visibility = known_overlap_ratio;
  pack_scan_points(scan, slot);

  scan_head_ = (scan_head_ + 1u) % scan_ring_.size();
  if (scan_count_ < scan_ring_.size()) {
    ++scan_count_;
  }

  if (capturing_post_ && stamp_s < trigger_stamp_s_) {
    capturing_post_ = false;
    last_dump_stamp_s_ = -1e18;
  }
  if (capturing_post_ && (stamp_s - trigger_stamp_s_) >= cfg_.post_seconds) {
    dispatch_snapshot();
  }
}

void BlackboxRecorder::trigger(double stamp_s, BlackboxTrigger reason)
{
  if (!cfg_.enabled || reason == BlackboxTrigger::kNone) {
    return;
  }
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  start_capture(stamp_s, reason);
  if (capturing_post_ && cfg_.post_seconds <= 0.0) {
    dispatch_snapshot();
  }
}

void BlackboxRecorder::checkpoint_global(double stamp_s, bool continue_capture)
{
  if (!cfg_.enabled || !std::isfinite(stamp_s)) {return;}
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  if (capturing_post_) {dispatch_snapshot();}
  if (continue_capture) {
    capturing_post_ = true;
    active_reason_ = BlackboxTrigger::kGlobalCheckpoint;
    trigger_stamp_s_ = stamp_s;
  }
}

void BlackboxRecorder::start_capture(double stamp_s, BlackboxTrigger reason)
{
  if (capturing_post_) {
    return;
  }
  if (stamp_s < last_dump_stamp_s_) {
    last_dump_stamp_s_ = -1e18;
  }
  if ((stamp_s - last_dump_stamp_s_) < cfg_.cooldown_s) {
    return;
  }
  capturing_post_ = true;
  active_reason_ = reason;
  trigger_stamp_s_ = stamp_s;
}

void BlackboxRecorder::dispatch_snapshot()
{
  const double win_start = trigger_stamp_s_ - cfg_.pre_seconds;
  const double win_end = trigger_stamp_s_ + cfg_.post_seconds;
  {
    std::lock_guard<std::mutex> lk(job_mtx_);
    if (job_pending_) {
      // 后台槽位尚未消费完，放弃本次避免阻塞主定位/建图线程
      dropped_snapshots_.fetch_add(1u, std::memory_order_relaxed);
      log_message(LogLevel::kWarn, "BlackboxRecorder", "snapshot dropped: writer queue full");
      capturing_post_ = false;
      return;
    }
    pending_job_.trigger_stamp_s = trigger_stamp_s_;
    pending_job_.reason = active_reason_;
    pending_job_.scans.clear();
    pending_job_.odoms.clear();
    pending_job_.faults.clear();

    const std::size_t s_cap = scan_ring_.size();
    const std::size_t s_start = (scan_head_ + s_cap - scan_count_) % s_cap;
    for (std::size_t i = 0; i < scan_count_; ++i) {
      const auto & rec = scan_ring_[(s_start + i) % s_cap];
      if (rec.stamp_s >= win_start && rec.stamp_s <= win_end + 1e-6) {
        pending_job_.scans.push_back(rec);
      }
    }

    const std::size_t o_cap = odom_ring_.size();
    const std::size_t o_start = (odom_head_ + o_cap - odom_count_) % o_cap;
    for (std::size_t i = 0; i < odom_count_; ++i) {
      const auto & rec = odom_ring_[(o_start + i) % o_cap];
      if (rec.stamp_s >= win_start && rec.stamp_s <= win_end + 1e-6) {
        pending_job_.odoms.push_back(rec);
      }
    }

    const std::size_t f_cap = fault_ring_.size();
    if (f_cap > 0u) {
      const std::size_t f_start = (fault_head_ + f_cap - fault_count_in_ring_) % f_cap;
      for (std::size_t i = 0; i < fault_count_in_ring_; ++i) {
        const auto & ev = fault_ring_[(f_start + i) % f_cap];
        if ((ev.stamp_s >= win_start && ev.stamp_s <= win_end + 1e-6) ||
          (ev.stamp_s == 0.0 && trigger_stamp_s_ <= 0.0))
        {
          pending_job_.faults.push_back(ev);
        }
      }
    }

    job_pending_ = true;
    last_dump_stamp_s_ = trigger_stamp_s_;
    capturing_post_ = false;
  }
  job_cv_.notify_one();
}

bool BlackboxRecorder::is_capturing_post() const
{
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  return capturing_post_;
}

std::vector<FaultEvent> BlackboxRecorder::recent_faults(std::size_t max_count) const
{
  std::lock_guard<std::mutex> rlk(ring_mtx_);
  std::vector<FaultEvent> out;
  const std::size_t f_cap = fault_ring_.size();
  if (f_cap == 0u || fault_count_in_ring_ == 0u || max_count == 0u) {
    return out;
  }
  const std::size_t n = std::min(max_count, fault_count_in_ring_);
  const std::size_t f_start = (fault_head_ + f_cap - n) % f_cap;
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    out.push_back(fault_ring_[(f_start + i) % f_cap]);
  }
  return out;
}

void BlackboxRecorder::set_map_hash(std::string hash)
{
  std::lock_guard<std::mutex> lk(job_mtx_);
  map_hash_ = std::move(hash);
}

void BlackboxRecorder::set_active_zones(std::string zones)
{
  std::lock_guard<std::mutex> lk(job_mtx_);
  active_zones_ = std::move(zones);
}

void BlackboxRecorder::set_role(std::string role)
{
  std::lock_guard<std::mutex> lk(job_mtx_);
  role_ = std::move(role);
}

void BlackboxRecorder::flush_and_wait(bool force_finalize)
{
  if (!cfg_.enabled) {
    return;
  }
  if (force_finalize) {
    std::lock_guard<std::mutex> rlk(ring_mtx_);
    if (capturing_post_) {
      dispatch_snapshot();
    }
  }
  std::unique_lock<std::mutex> lk(job_mtx_);
  idle_cv_.wait(lk, [&]() {
      return !job_pending_ && !writer_busy_ && pending_fault_journal_.empty();
    });
}

void BlackboxRecorder::writer_loop()
{
  (void)set_current_thread_name("sloc_blackbox");
  BlackboxBundle local_job;
  local_job.scans.reserve(scan_ring_.size());
  local_job.odoms.reserve(odom_ring_.size());
  local_job.faults.reserve(fault_ring_.size());
  std::vector<FaultEvent> journal_batch;
  journal_batch.reserve(64u);
  while (true) {
    bool has_bundle = false;
    journal_batch.clear();
    {
      std::unique_lock<std::mutex> lk(job_mtx_);
      job_cv_.wait(lk, [&]() {
          return stop_writer_ || job_pending_ || !pending_fault_journal_.empty();
        });
      if (stop_writer_ && !job_pending_ && pending_fault_journal_.empty()) {
        break;
      }
      if (job_pending_) {
        std::swap(local_job, pending_job_);
        job_pending_ = false;
        has_bundle = true;
      }
      if (!pending_fault_journal_.empty()) {
        journal_batch.swap(pending_fault_journal_);
      }
      writer_busy_ = true;
    }

    if (!journal_batch.empty()) {
      append_fault_journal_batch(journal_batch);
    }
    if (has_bundle) {
      if (write_bundle_to_disk(local_job)) {
        dump_count_.fetch_add(1u, std::memory_order_release);
        enforce_disk_quota();
      } else {
        write_errors_.fetch_add(1u, std::memory_order_relaxed);
      }
    }

    {
      std::lock_guard<std::mutex> lk(job_mtx_);
      writer_busy_ = false;
    }
    idle_cv_.notify_all();
  }
}

void BlackboxRecorder::append_fault_journal_batch(const std::vector<FaultEvent> & batch)
{
  if (!cfg_.enable_fault_journal || batch.empty()) {
    return;
  }
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(cfg_.output_dir, ec);
  if (ec) {
    write_errors_.fetch_add(1u, std::memory_order_relaxed);
    return;
  }

  const fs::path journal_path = fs::path(cfg_.output_dir) / "fault_events.jsonl";
  if (cfg_.max_fault_journal_bytes > 0u && fs::exists(journal_path, ec) && !ec) {
    const auto sz = fs::file_size(journal_path, ec);
    if (!ec && sz >= cfg_.max_fault_journal_bytes) {
      const fs::path prev_path = fs::path(cfg_.output_dir) / "fault_events.jsonl.prev";
      fs::remove(prev_path, ec);
      fs::rename(journal_path, prev_path, ec);
    }
  }

  std::ofstream ofs(journal_path, std::ios::out | std::ios::app);
  if (!ofs.is_open()) {
    write_errors_.fetch_add(1u, std::memory_order_relaxed);
    return;
  }
  ofs << std::fixed;
  for (const auto & ev : batch) {
    ofs << "{\"stamp_s\":" << std::setprecision(6) << json_safe(ev.stamp_s)
        << ",\"source\":\"" << fault_source_name(ev.source) << "\""
        << ",\"severity\":\"" << fault_severity_name(ev.severity) << "\""
        << ",\"code_id\":" << static_cast<std::uint16_t>(ev.code)
        << ",\"code\":\"" << fault_code_name(ev.code) << "\""
        << ",\"v1\":" << std::setprecision(4) << json_safe(ev.value1)
        << ",\"v2\":" << json_safe(ev.value2)
        << ",\"detail\":\"" << sanitize_json_str(ev.detail_str()) << "\"}\n";
  }
  ofs.flush();
  if (!ofs.good()) {
    write_errors_.fetch_add(1u, std::memory_order_relaxed);
  }
}

bool BlackboxRecorder::write_bundle_to_disk(const BlackboxBundle & job)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(cfg_.output_dir, ec);
  if (ec) {
    return false;
  }

  const std::int64_t stamp_ms = static_cast<std::int64_t>(std::llround(job.trigger_stamp_s * 1e3));
  std::ostringstream base;
  base << "bb_" << std::setw(13) << std::setfill('0') << std::max<std::int64_t>(0, stamp_ms)
       << "_" << blackbox_trigger_name(job.reason);
  const fs::path bin_path = fs::path(cfg_.output_dir) / (base.str() + ".slocbb");
  const fs::path bin_tmp = fs::path(cfg_.output_dir) / (base.str() + ".slocbb.tmp");
  const fs::path json_path = fs::path(cfg_.output_dir) / (base.str() + ".json");
  const fs::path json_tmp = fs::path(cfg_.output_dir) / (base.str() + ".json.tmp");

  if (!save_blackbox_bundle(bin_tmp.string(), job)) {
    fs::remove(bin_tmp, ec);
    return false;
  }
  fs::rename(bin_tmp, bin_path, ec);
  if (ec) {
    fs::remove(bin_tmp, ec);
    return false;
  }

  // 写出人类可读 JSON 摘要（过滤 NaN/Inf + 临时文件原子替换）
  bool json_ok = false;
  {
    std::ofstream jfs(json_tmp, std::ios::trunc);
    if (jfs.is_open()) {
      jfs << std::fixed << std::setprecision(4);
      std::string cur_map_hash;
      std::string cur_active_zones;
      std::string cur_role;
      {
        std::lock_guard<std::mutex> lk(job_mtx_);
        cur_map_hash = map_hash_;
        cur_active_zones = active_zones_;
        cur_role = role_;
      }
      jfs << "{\n"
          << "  \"version\": \"" << version_string() << "\",\n"
          << "  \"role\": \"" << sanitize_json_str(cur_role) << "\",\n"
          << "  \"map_hash\": \"" << sanitize_json_str(cur_map_hash) << "\",\n"
          << "  \"active_zones\": \"" << sanitize_json_str(cur_active_zones) << "\",\n"
          << "  \"trigger_stamp_s\": " << json_safe(job.trigger_stamp_s) << ",\n"
          << "  \"reason\": \"" << blackbox_trigger_name(job.reason) << "\",\n"
          << "  \"num_scans\": " << job.scans.size() << ",\n"
          << "  \"num_odoms\": " << job.odoms.size() << ",\n"
          << "  \"num_faults\": " << job.faults.size() << ",\n"
          << "  \"binary_file\": \"" << bin_path.filename().string() << "\"";
      if (!job.scans.empty()) {
        const auto it = std::min_element(
          job.scans.begin(), job.scans.end(),
          [&](const PackedScanRecord & a, const PackedScanRecord & b) {
            return std::abs(a.stamp_s - job.trigger_stamp_s) <
                   std::abs(b.stamp_s - job.trigger_stamp_s);
          });
        jfs << ",\n  \"trigger_frame\": {\n"
            << "    \"stamp_s\": " << json_safe(it->stamp_s) << ",\n"
            << "    \"state\": \"" << loc_state_name(it->state) << "\",\n"
            << "    \"accepted\": " << (it->accepted ? "true" : "false") << ",\n"
            << "    \"score\": " << json_safe(it->score) << ",\n"
            << "    \"inlier_ratio\": " << json_safe(it->inlier_ratio) << ",\n"
            << "    \"reject_streak\": " << it->reject_streak << ",\n"
            << "    \"reject_flags\": " << it->diag.reject_flags << ",\n"
            << "    \"raw_score\": " << json_safe(it->diag.raw_score) << ",\n"
            << "    \"wall_visibility\": " << json_safe(it->diag.wall_visibility) << ",\n"
            << "    \"frontier_visibility\": "
            << json_safe(it->diag.frontier_visibility) << ",\n"
            << "    \"short_ratio\": " << json_safe(it->diag.short_ratio) << ",\n"
            << "    \"frontier_ratio\": " << json_safe(it->diag.frontier_ratio) << ",\n"
            << "    \"mahal_dist\": " << json_safe(it->diag.mahal_dist) << "\n"
            << "  }";
      }
      if (!job.faults.empty()) {
        std::map<std::string, std::size_t> counts;
        for (const auto & f : job.faults) {
          ++counts[fault_code_name(f.code)];
        }
        jfs << ",\n  \"fault_counts\": {";
        bool first_c = true;
        for (const auto & kv : counts) {
          if (!first_c) {jfs << ", ";}
          first_c = false;
          jfs << "\"" << kv.first << "\": " << kv.second;
        }
        jfs << "},\n  \"faults\": [\n";
        const std::size_t start_idx = (job.faults.size() > 64u) ? (job.faults.size() - 64u) : 0u;
        for (std::size_t i = start_idx; i < job.faults.size(); ++i) {
          const auto & f = job.faults[i];
          jfs << "    {\"stamp_s\": " << json_safe(f.stamp_s)
              << ", \"source\": \"" << fault_source_name(f.source) << "\""
              << ", \"severity\": \"" << fault_severity_name(f.severity) << "\""
              << ", \"code\": \"" << fault_code_name(f.code) << "\""
              << ", \"v1\": " << json_safe(f.value1)
              << ", \"v2\": " << json_safe(f.value2)
              << ", \"detail\": \"" << sanitize_json_str(f.detail_str()) << "\"}";
          if (i + 1u < job.faults.size()) {jfs << ",";}
          jfs << "\n";
        }
        jfs << "  ]\n";
      } else {
        jfs << "\n";
      }
      jfs << "}\n";
      jfs.flush();
      json_ok = jfs.good();
    }
  }
  if (json_ok) {
    fs::rename(json_tmp, json_path, ec);
    if (ec) {
      fs::remove(json_tmp, ec);
    }
  } else {
    fs::remove(json_tmp, ec);
  }
  return true;
}

void BlackboxRecorder::enforce_disk_quota()
{
  if (cfg_.max_files == 0) {
    return;
  }
  namespace fs = std::filesystem;
  std::error_code ec;
  std::vector<fs::path> bundles;
  for (const auto & entry : fs::directory_iterator(cfg_.output_dir, ec)) {
    if (ec) {
      return;
    }
    if (entry.is_regular_file() && entry.path().extension() == ".slocbb") {
      bundles.push_back(entry.path());
    }
  }
  if (bundles.size() <= cfg_.max_files) {
    return;
  }
  // 文件名以零填充毫秒时间戳前缀排序，字典序即时间先后顺序
  std::sort(bundles.begin(), bundles.end());
  const std::size_t to_remove = bundles.size() - cfg_.max_files;
  for (std::size_t i = 0; i < to_remove; ++i) {
    fs::remove(bundles[i], ec);
    fs::path companion_json = bundles[i];
    companion_json.replace_extension(".json");
    fs::remove(companion_json, ec);
  }
}

}  // namespace sloc
