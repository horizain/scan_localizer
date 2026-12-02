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
// BlackboxRecorder —— 低内存环形缓冲黑匣子（ROS 无关，统一服务定位与建图排障）
//
// 职责：
// - 启动时一次性预分配固定环形缓冲（激光 + 里程计 + 错误事件），主线程运行期零堆分配；
// - 接入定位与建图全链路可识别错误事件（门控拒绝、状态降级/丢失、传感器异常、标定告警、
//   全局搜索超时/失败、建图匹配失败、急转写图保护、PCM/闭环拦截、位姿图未收敛、IO 失败等）；
// - 后台低优先级线程异步落盘：
//   1. 紧凑二进制事故包 (.slocbb v2，向下兼容 v1) + 可读摘要 (.json) + 磁盘配额轮转；
//   2. 全量错误事件流水日志 (fault_events.jsonl，带容量上限轮转，即使处于事故包冷却期也不丢错)。
// ============================================================================
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "scan_slam/common/fault_event.hpp"
#include "scan_slam/localizer/localizer_core.hpp"

namespace sloc
{

enum class BlackboxTrigger : std::uint8_t
{
  kNone = 0,
  kEnterGlobal = 1,
  kEnterLost = 2,
  kWallPhysReject = 3,
  kRejectStreak = 4,
  kExternalRequest = 5,
  kGlobalCheckpoint = 6,
  kEnterDegraded = 7,
  kSensorAnomaly = 8,
  kCalibAlarm = 9,
  kGlobalFailure = 10,
  kMapMatchFailure = 11,
  kMapWriteGuard = 12,
  kMapLoopAnomaly = 13,
  kIoOrSystemError = 14,
};

const char * blackbox_trigger_name(BlackboxTrigger reason);
BlackboxTrigger default_trigger_for_fault(FaultCode code);

struct BlackboxConfig
{
  std::string output_dir{"/var/log/slamware/blackbox"};
  std::string role{"localizer"};    // "localizer" 或 "mapper"
  double pre_seconds{30.0};
  double post_seconds{30.0};
  double scan_hz{10.0};
  double odom_hz{50.0};
  double cooldown_s{60.0};
  int reject_streak_trigger{5};
  std::size_t max_files{20};        // 目录内最多保留的事故包数量（环形淘汰最老文件）
  std::size_t fault_ring_capacity{512};
  bool enable_fault_journal{true};  // 始终异步落盘 fault_events.jsonl，冷却期也不丢错误
  std::size_t max_fault_journal_bytes{4u * 1024u * 1024u};
  bool trigger_on_degraded{true};
  bool enabled{true};
};

// 固定尺寸扫描与诊断快照（单帧 ~4.2 KB，消除运行期 vector 动态分配）
struct PackedScanRecord
{
  static constexpr std::size_t kMaxPoints = 512;
  double stamp_s{0.0};
  Pose2 out_pose{};
  LocState state{LocState::UNINIT};
  bool accepted{false};
  double score{0.0};
  double inlier_ratio{0.0};
  int reject_streak{0};
  FrameDiagnostics diag{};
  std::uint16_t num_points{0};
  std::array<float, kMaxPoints * 2> xy{};  // 交错存 [x0, y0, x1, y1, ...]
};

struct PackedOdomRecord
{
  double stamp_s{0.0};
  Pose2 odom_pose{};
  double imu_yaw{0.0};
  bool has_imu{false};
};

// 落盘与离线回放使用的完整事故包
struct BlackboxBundle
{
  double trigger_stamp_s{0.0};
  BlackboxTrigger reason{BlackboxTrigger::kNone};
  std::vector<PackedOdomRecord> odoms;
  std::vector<PackedScanRecord> scans;
  std::vector<FaultEvent> faults;
};

// 将 PackedScanRecord 还原为 LocalizerCore::on_scan 可直接回放的 Scan
Scan unpack_scan(const PackedScanRecord & rec);

// 紧凑二进制事故包 (.slocbb) 读写接口（含魔数、版本 v1/v2 与边界校验）
bool save_blackbox_bundle(const std::string & path, const BlackboxBundle & bundle);
bool load_blackbox_bundle(const std::string & path, BlackboxBundle & out_bundle);

class BlackboxRecorder {
public:
  explicit BlackboxRecorder(BlackboxConfig cfg = {});
  ~BlackboxRecorder();

  BlackboxRecorder(const BlackboxRecorder &) = delete;
  BlackboxRecorder & operator=(const BlackboxRecorder &) = delete;

  // 实时线程调用：O(1) 写入高频里程计/IMU，零堆分配
  void record_odom(
    double stamp_s, const Pose2 & odom_pose,
    double imu_yaw = 0.0, bool has_imu = false);

  // 实时线程调用（定位）：写入激光与诊断快照，自动记录全部可识别错误并监测触发条件
  void record_scan(double stamp_s, const Scan & scan, const CoreOutput & out);

  // 实时线程调用（建图）：写入激光与建图诊断快照，推动后窗捕获与落盘
  void record_mapper_scan(
    double stamp_s, const Scan & scan, const Pose2 & pose,
    bool match_accepted, double match_score, double match_inlier_ratio,
    double known_overlap_ratio, int consecutive_failures,
    std::uint32_t mapper_fault_flags, bool map_write_allowed);

  // 记录结构化错误事件（始终进入环形缓冲与 fault_events.jsonl；可选触发 .slocbb 事故包）
  void record_fault(
    const FaultEvent & ev,
    bool trigger_bundle = false,
    BlackboxTrigger override_reason = BlackboxTrigger::kNone);

  // 供外部桥接层（如收到外部 TRIGGER_GLOBAL 或 CLI 指令）主动触发
  void trigger(double stamp_s, BlackboxTrigger reason);

  // Close the current window and optionally start a new global-recovery window.
  // This bypasses anomaly cooldown and never waits for disk I/O.
  void checkpoint_global(double stamp_s, bool continue_capture);

  // 设置当前地图内容指纹、激活语义区与角色（写入 .json 摘要便于现场溯源）
  void set_map_hash(std::string hash);
  void set_active_zones(std::string zones);
  void set_role(std::string role);

  // 等待后台落盘队列清空；force_finalize=true 时强制提交当前未满后窗的录制
  void flush_and_wait(bool force_finalize = false);

  std::size_t dump_count() const {return dump_count_.load(std::memory_order_acquire);}
  std::size_t fault_count() const {return fault_count_.load(std::memory_order_acquire);}
  std::size_t dropped_snapshots() const
  {
    return dropped_snapshots_.load(std::memory_order_acquire);
  }
  std::size_t write_errors() const {return write_errors_.load(std::memory_order_acquire);}
  bool is_capturing_post() const;
  std::vector<FaultEvent> recent_faults(std::size_t max_count = 64u) const;

private:
  void push_fault_locked(const FaultEvent & ev);
  void start_capture(double stamp_s, BlackboxTrigger reason);
  void dispatch_snapshot();
  void writer_loop();
  bool write_bundle_to_disk(const BlackboxBundle & job);
  void append_fault_journal_batch(const std::vector<FaultEvent> & batch);
  void enforce_disk_quota();

  BlackboxConfig cfg_;
  mutable std::mutex ring_mtx_;
  std::vector<PackedScanRecord> scan_ring_;
  std::vector<PackedOdomRecord> odom_ring_;
  std::vector<FaultEvent> fault_ring_;
  std::size_t scan_head_{0};
  std::size_t scan_count_{0};
  std::size_t odom_head_{0};
  std::size_t odom_count_{0};
  std::size_t fault_head_{0};
  std::size_t fault_count_in_ring_{0};

  // 触发与后窗状态机（在 ring_mtx_ 保护下访问）
  bool capturing_post_{false};
  BlackboxTrigger active_reason_{BlackboxTrigger::kNone};
  double trigger_stamp_s_{0.0};
  double last_dump_stamp_s_{-1e18};
  double last_scan_stamp_s_{-1e18};
  LocState prev_state_{LocState::UNINIT};
  std::string map_hash_;
  std::string active_zones_;
  std::string role_;

  // 后台异步写盘线程
  std::mutex job_mtx_;
  std::condition_variable job_cv_;
  std::condition_variable idle_cv_;
  bool stop_writer_{false};
  bool job_pending_{false};
  bool writer_busy_{false};
  BlackboxBundle pending_job_;
  std::vector<FaultEvent> pending_fault_journal_;
  std::atomic<std::size_t> dump_count_{0};
  std::atomic<std::size_t> fault_count_{0};
  std::atomic<std::size_t> dropped_snapshots_{0};
  std::atomic<std::size_t> write_errors_{0};
  std::thread writer_thread_;
};

}  // namespace sloc
