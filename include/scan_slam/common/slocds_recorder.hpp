// Copyright 2026 horizain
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
// SlocdsRecorder —— 零 ROS 依赖工业级异步流式 .slocds 录制器
//
// 设计原则：
//   · 默认关闭零开销（未开启时仅一次原子读即返回）；
//   · 开启后在独立低优先级后台线程异步落盘（SCAN + 可选 INTENSITY + IMU +
//     ODOM + FAULT 错误事件流 + # META 元数据注释），队列满时丢弃新包绝不阻塞
//     扫描匹配热路径；
//   · 支持单文件字节上限自动滚动轮转（防止长时录制撑爆嵌入式存储）与停录 fsync
//     掉电落盘保护；
//   · 录制文件与 scan_mapper_dataset_eval / tools/eval_lidar_intensity.py 100% 兼容。
// ============================================================================
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "scan_slam/common/fault_event.hpp"
#include "scan_slam/common/se2.hpp"

namespace sloc
{

class SlocdsRecorder
{
public:
  explicit SlocdsRecorder(std::size_t max_queued_lines = 4096u);
  ~SlocdsRecorder();

  SlocdsRecorder(const SlocdsRecorder &) = delete;
  SlocdsRecorder & operator=(const SlocdsRecorder &) = delete;

  bool start(
    const std::string & path,
    std::string & err,
    std::size_t max_file_bytes = 0u,
    std::size_t max_rotated_files = 5u);
  void stop();

  bool is_recording() const {return recording_.load(std::memory_order_acquire);}
  std::uint64_t recorded_scans() const {return recorded_scans_.load(std::memory_order_relaxed);}
  std::uint64_t recorded_imus() const {return recorded_imus_.load(std::memory_order_relaxed);}
  std::uint64_t recorded_odoms() const {return recorded_odoms_.load(std::memory_order_relaxed);}
  std::uint64_t recorded_faults() const {return recorded_faults_.load(std::memory_order_relaxed);}
  std::uint64_t dropped_records() const {return dropped_records_.load(std::memory_order_relaxed);}
  std::uint64_t write_errors() const {return write_errors_.load(std::memory_order_relaxed);}
  std::uint64_t bytes_written() const {return bytes_written_.load(std::memory_order_relaxed);}
  std::uint64_t rotations() const {return rotations_.load(std::memory_order_relaxed);}
  std::string output_path() const;

  void record_meta(const std::string & key, const std::string & value);
  void record_odom(
    double stamp_s, const Pose2 & odom_pose,
    double vx = 0.0, double vy = 0.0, double wz = 0.0);
  void record_scan(double stamp_s, const Pose2 & odom_pose, const Scan & scan);
  void record_imu(double stamp_s, double wz);
  void record_fault(const FaultEvent & ev);

private:
  void enqueue_line(std::string line);
  void writer_loop(std::string path, std::size_t max_file_bytes, std::size_t max_rotated_files);
  bool rotate_files(
    const std::string & path,
    std::size_t max_rotated_files,
    std::vector<std::pair<std::string, std::string>> & metas);

  std::size_t max_queued_lines_{4096u};
  std::atomic<bool> recording_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<std::uint64_t> recorded_scans_{0};
  std::atomic<std::uint64_t> recorded_imus_{0};
  std::atomic<std::uint64_t> recorded_odoms_{0};
  std::atomic<std::uint64_t> recorded_faults_{0};
  std::atomic<std::uint64_t> dropped_records_{0};
  std::atomic<std::uint64_t> write_errors_{0};
  std::atomic<std::uint64_t> bytes_written_{0};
  std::atomic<std::uint64_t> rotations_{0};

  mutable std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  std::vector<std::pair<std::string, std::string>> cached_metas_;
  std::string output_path_;
  std::thread writer_thread_;
};

}  // namespace sloc
