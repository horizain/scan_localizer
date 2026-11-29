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
// LocalizerPipeline —— 零 ROS 依赖的线程安全端到端定位编排外观类
//
// 为无 ROS 宿主（如 scan_localizer_sdp_bridge 或嵌入式独立进程）提供与
// LocalizerNode 对齐的完整能力：双锁并发安全、运动去畸变、Odom/IMU 同步、
// 语义区域策略、异步全局重定位、黑匣子录制与断电锚点持久化。
// ============================================================================
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "scan_localizer/async_global_worker.hpp"
#include "scan_localizer/blackbox_recorder.hpp"
#include "scan_localizer/localizer_core.hpp"
#include "scan_localizer/map_field.hpp"
#include "scan_localizer/map_io.hpp"
#include "scan_localizer/matchers.hpp"
#include "scan_localizer/odom_sync_buffer.hpp"
#include "scan_localizer/pose_persistence.hpp"
#include "scan_localizer/scan_filter.hpp"
#include "scan_localizer/se2.hpp"
#include "scan_localizer/semantic_zone.hpp"

namespace sloc
{

struct PipelineConfig
{
  CoreConfig core{};
  ScanFilterConfig filter{};
  std::string matcher_name{"composed"};
  double likelihood_sigma{0.20};
  double ndt_voxel{0.5};
  int map_max_pool_levels{8};
  std::size_t map_max_memory_mb{0};
  bool use_global_search{true};
  bool global_async{true};
  GlobalWorkerConfig global_worker{};
  double global_retry_cooldown_s{1.5};
  double global_retry_move_m{0.15};
  double odom_timeout_s{1.0};
  BlackboxConfig blackbox{};
  std::string pose_persist_path{};
  double pose_persist_interval_s{15.0};
  bool semantic_zones_strict_hash{false};
};

class LocalizerPipeline {
public:
  explicit LocalizerPipeline(PipelineConfig cfg = {});
  ~LocalizerPipeline();

  LocalizerPipeline(const LocalizerPipeline &) = delete;
  LocalizerPipeline & operator=(const LocalizerPipeline &) = delete;

  bool load_map(
    const OccupancyGrid & grid, bool keep_pose = true,
    const std::string & zones_json_path = "");
  bool load_map_yaml(
    const std::string & yaml_path, bool keep_pose = true,
    const std::string & zones_json_path = "");

  void set_initial_pose(const Pose2 & pose);
  bool request_global(bool manual = true);

  void push_odom(
    double stamp_s, const Pose2 & odom_pose,
    double vx = 0.0, double vy = 0.0, double wz = 0.0);
  void push_imu_gyro(double stamp_s, double wz, double max_dt_s = 0.5);

  CoreOutput process_scan(
    double stamp_s, const Scan & scan,
    const std::vector<double> & rel_times_s = {});

  bool has_map() const;
  LocState state() const;
  Pose2 pose() const;
  Pose2 map_to_odom() const;
  std::string map_hash() const;
  std::string active_zones() const;

private:
  GlobalResult run_global_locked(const Scan & scan, double cur_stamp_s);
  void sync_effective_config_locked();

  PipelineConfig cfg_;
  // 严格锁序：state_mtx_ -> sensor_mtx_
  mutable std::mutex state_mtx_;
  mutable std::mutex sensor_mtx_;

  OdomSyncBuffer odom_sync_{200};
  double imu_yaw_{0.0};
  double last_imu_wz_{0.0};
  double last_imu_stamp_s_{0.0};
  double pending_imu_dt_{0.0};
  bool has_pending_imu_{false};
  bool imu_started_{false};

  std::shared_ptr<MapField> field_;
  std::shared_ptr<Matcher> matcher_;
  std::unique_ptr<LocalizerCore> core_;
  std::unique_ptr<AsyncGlobalWorker> global_worker_;
  std::shared_ptr<BlackboxRecorder> blackbox_;
  std::shared_ptr<SemanticZoneMap> zone_map_;
  GlobalRetryGate retry_gate_{};

  ZoneMask active_zone_mask_{};
  std::string active_zones_str_;
  ScanFilterConfig effective_filter_cfg_{};
  LocState last_zone_eval_state_{LocState::UNINIT};
  bool last_zone_manual_global_{false};
  double last_pose_persist_s_{-1e18};
  double active_scan_stamp_s_{0.0};
};

}  // namespace sloc
