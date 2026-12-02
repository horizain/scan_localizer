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
// MapperPipeline —— 零 ROS 依赖的线程安全端到端 2D SLAM 建图编排外观类
//
// 与 LocalizerPipeline 对称设计：
//   · 严格双锁序（state_mtx_ -> sensor_mtx_），支持 odom/imu/scan/诊断多线程并发；
//   · 复用 OdomSyncBuffer 实现时间戳对齐插值与常速度扫描去畸变；
//   · 集成 AsyncLoopWorker 后台异步闭环线程，建图前端零阻塞；
//   · 透传 IMU 陀螺航向融合与在线零偏估计 b_g，抗重度轮式旋转打滑；
//   · 一键收尾等待后台闭环完成、全局 PGO 并导出标准 YAML + PGM。
// ============================================================================
#include <atomic>
#include <deque>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "scan_slam/common/control_ipc.hpp"
#include "scan_slam/common/odom_sync_buffer.hpp"
#include "scan_slam/common/slocds_recorder.hpp"
#include "scan_slam/common/se2.hpp"
#include "scan_slam/mapper/async_loop_worker.hpp"
#include "scan_slam/mapper/mapper_core.hpp"

namespace sloc
{

struct MapperPipelineConfig
{
  MapperConfig core{};
  LoopWorkerConfig loop_worker{};
  double odom_timeout_s{1.0};
  double max_imu_dt_s{0.5};
  // 可选本机 UDS 旁路控制面路径（默认空关闭零开销；如 /tmp/scan_slam_mapper.sock）
  std::string control_socket_path{};
};

struct MapperPipelineDiagnostics
{
  Pose2 pose{};
  Pose2 map_to_odom{};
  double gyro_bias{0.0};
  std::size_t num_keyframes{0};
  std::size_t num_finished_submaps{0};
  std::size_t num_loop_closures{0};
  std::size_t num_global_loop_closures{0};
  bool worker_busy{false};
  std::uint64_t worker_completed{0};
  std::uint64_t worker_dropped{0};
  std::uint64_t worker_found{0};
  std::uint64_t worker_global_found{0};
  double match_cpu_ms{0.0};
  double loop_cpu_ms{0.0};
  double mapbuild_cpu_ms{0.0};
  std::size_t num_pruned_submaps{0};
  OnlineCalibStatus online_calib{};
  double ct_time_offset_s{0.0};
  IntensityDiagnostics intensity_diag{};
};

class MapperPipeline
{
public:
  explicit MapperPipeline(MapperPipelineConfig cfg = {});
  ~MapperPipeline();

  MapperPipeline(const MapperPipeline &) = delete;
  MapperPipeline & operator=(const MapperPipeline &) = delete;

  // 多线程安全传感器输入
  void push_odom(
    double stamp_s, const Pose2 & odom_pose,
    double vx = 0.0, double vy = 0.0, double wz = 0.0);

  bool push_imu_gyro(double stamp_s, double wz);

  // 处理一帧激光扫描（自动拉取异步闭环结果、插值 odom、去畸变并提交新闭环任务）
  MapperUpdate process_scan(
    double stamp_s,
    const Scan & scan,
    const std::vector<double> & rel_times_s = {});

  // 显式传入扫描时刻的 odom 位姿（供已有 TF2 精确查询的 ROS 2 节点调用，支持统一去畸变）
  MapperUpdate process_scan_with_odom(
    double stamp_s,
    const Scan & scan,
    bool have_odom,
    const Pose2 & odom_at_scan,
    const std::vector<double> & rel_times_s = {});

  // 等待后台闭环线程空闲并消费全部已发现的闭环边
  bool wait_async_idle(int timeout_ms = 5000);
  bool finalize_and_keyframe_poses(
    std::vector<Pose2> & out_poses,
    int wait_timeout_ms = 10000);

  // 线程安全导出当前全局地图（不阻塞或丢弃状态）
  OccupancyGrid build_global_map() const;

  // 等待异步闭环完成、执行全局位姿图优化并保存 YAML + PGM
  // 在指定 ROI 框内导出局部高精度补丁图（如 2cm，供对接区定位复用）
  OccupancyGrid build_roi_patch_map(
    double min_x, double max_x, double min_y, double max_y,
    double resolution_m = 0.02, double margin_m = 1.0) const;
  bool save_roi_patch_map(
    const std::string & base_path,
    double min_x, double max_x, double min_y, double max_y,
    double resolution_m, std::string & err, double margin_m = 1.0);

  bool finalize_and_save_map(
    const std::string & base_path, std::string & err,
    int wait_timeout_ms = 5000, bool * async_idle_out = nullptr);

  // 线程安全保存/加载二进制 .ssmap 会话（支持多会话续建与局部更新）
  bool save_session(
    const std::string & ssmap_path, std::string & err,
    int wait_timeout_ms = 5000, bool * async_idle_out = nullptr);

  bool load_session(
    const std::string & ssmap_path,
    std::string & err,
    const Pose2 & resume_pose_hint = Pose2{},
    bool has_resume_hint = false);

  // 重置建图会话并使在途异步闭环任务失效
  void reset();

  Pose2 pose() const;
  Pose2 map_to_odom() const;
  double gyro_bias() const;
  OnlineCalibStatus online_calib_status() const;
  MapperPipelineDiagnostics diagnostics() const;
  bool start_control_ipc(const std::string & socket_path, std::string & err);
  void stop_control_ipc();
  bool start_recording(const std::string & out_path, std::string & err);
  void stop_recording();

private:
  int drain_and_apply_async_loops_locked();
  std::string handle_control_json(const std::string & req_json);

  MapperPipelineConfig cfg_{};
  // 严格锁序：state_mtx_ -> sensor_mtx_
  mutable std::mutex state_mtx_;
  mutable std::mutex sensor_mtx_;

  OdomSyncBuffer odom_sync_{200};
  bool has_last_imu_{false};
  double last_imu_stamp_s_{0.0};
  double last_imu_wz_{0.0};
  double pending_imu_dyaw_{0.0};
  double pending_imu_dt_{0.0};
  std::deque<ImuGyroSample> imu_gyro_ring_;

  bool has_last_scan_odom_{false};
  double last_scan_odom_stamp_s_{0.0};
  Pose2 last_scan_odom_{};
  Pose2 map_to_odom_{};

  double last_match_cpu_ms_{0.0};
  mutable std::atomic<std::uint64_t> last_mapbuild_cpu_us_{0};
  mutable std::mutex map_cache_mtx_;
  mutable std::uint64_t cached_map_version_{0};
  mutable OccupancyGrid cached_global_map_{};
  MapperCore core_;
  AsyncLoopWorker loop_worker_;
  SlocdsRecorder recorder_{};
  ControlIpcServer control_ipc_{};
};

}  // namespace sloc
