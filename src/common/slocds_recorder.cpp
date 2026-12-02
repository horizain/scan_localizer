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

#include "scan_slam/common/slocds_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>
#include <vector>

#include "scan_slam/common/thread_utils.hpp"

namespace sloc
{

SlocdsRecorder::SlocdsRecorder(std::size_t max_queued_lines)
: max_queued_lines_(std::max<std::size_t>(64u, max_queued_lines))
{
}

SlocdsRecorder::~SlocdsRecorder()
{
  stop();
}

bool SlocdsRecorder::start(const std::string & path, std::string & err)
{
  if (path.empty()) {
    err = "SlocdsRecorder::start: empty output path";
    return false;
  }
  stop();

  std::error_code ec;
  const std::filesystem::path p(path);
  if (p.has_parent_path()) {
    std::filesystem::create_directories(p.parent_path(), ec);
  }
  {
    std::ofstream probe(path, std::ios::out | std::ios::trunc);
    if (!probe.is_open()) {
      err = "SlocdsRecorder::start: cannot open output file: " + path;
      return false;
    }
  }

  {
    std::lock_guard<std::mutex> lk(mtx_);
    queue_.clear();
    output_path_ = path;
  }
  recorded_scans_.store(0u, std::memory_order_relaxed);
  dropped_records_.store(0u, std::memory_order_relaxed);
  stop_requested_.store(false, std::memory_order_release);
  recording_.store(true, std::memory_order_release);
  writer_thread_ = std::thread(&SlocdsRecorder::writer_loop, this, path);
  return true;
}

void SlocdsRecorder::stop()
{
  if (!recording_.exchange(false, std::memory_order_acq_rel) && !writer_thread_.joinable()) {
    return;
  }
  stop_requested_.store(true, std::memory_order_release);
  cv_.notify_all();
  if (writer_thread_.joinable()) {
    writer_thread_.join();
  }
}

std::string SlocdsRecorder::output_path() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return output_path_;
}

void SlocdsRecorder::enqueue_line(std::string line)
{
  std::lock_guard<std::mutex> lk(mtx_);
  if (queue_.size() >= max_queued_lines_) {
    dropped_records_.fetch_add(1u, std::memory_order_relaxed);
    return;
  }
  queue_.push_back(std::move(line));
  cv_.notify_one();
}

void SlocdsRecorder::record_scan(double stamp_s, const Pose2 & odom_pose, const Scan & scan)
{
  if (!recording_.load(std::memory_order_acquire) || scan.points.empty()) {
    return;
  }
  // 将笛卡尔点云按极角重排为标准 SCAN + 可选 INTENSITY 流，100% 兼容 dataset_eval 与盲测脚本
  struct Beam
  {
    double ang;
    double r;
    float inten;
  };
  const bool has_int = scan.hasIntensities();
  std::vector<Beam> beams;
  beams.reserve(scan.points.size());
  double rmax = 1.0;
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const Vec2 & pt = scan.points[i];
    if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) {
      continue;
    }
    const double r = pt.norm();
    if (r < 0.02) {
      continue;
    }
    rmax = std::max(rmax, r + 0.5);
    const float iv = has_int ? scan.intensities[i] : 0.0f;
    beams.push_back({std::atan2(pt.y(), pt.x()), r, std::isfinite(iv) ? iv : 0.0f});
  }
  if (beams.size() < 2u) {
    return;
  }
  std::sort(
    beams.begin(), beams.end(),
    [](const Beam & a, const Beam & b) {return a.ang < b.ang;});
  const double amin = beams.front().ang;
  const double ainc = (beams.back().ang - amin) / static_cast<double>(beams.size() - 1u);

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6)
      << "SCAN " << stamp_s << " "
      << odom_pose.x << " " << odom_pose.y << " " << odom_pose.theta << " "
      << std::setprecision(7) << amin << " " << ainc << " "
      << std::setprecision(3) << rmax << " " << beams.size();
  oss << std::setprecision(4);
  for (const auto & b : beams) {
    oss << " " << b.r;
  }
  oss << "\n";
  if (has_int) {
    oss << std::setprecision(6) << "INTENSITY " << stamp_s << " " << beams.size()
        << std::setprecision(3);
    for (const auto & b : beams) {
      oss << " " << b.inten;
    }
    oss << "\n";
  }
  recorded_scans_.fetch_add(1u, std::memory_order_relaxed);
  enqueue_line(oss.str());
}

void SlocdsRecorder::record_imu(double stamp_s, double wz)
{
  if (!recording_.load(std::memory_order_acquire) || !std::isfinite(wz)) {
    return;
  }
  char buf[96];
  std::snprintf(buf, sizeof(buf), "IMU %.6f %.6f\n", stamp_s, wz);
  enqueue_line(std::string(buf));
}

void SlocdsRecorder::writer_loop(std::string path)
{
  const ScopedThreadName scoped_name("sloc_rec");
  std::ofstream ofs(path, std::ios::out | std::ios::app);
  if (!ofs.is_open()) {
    recording_.store(false, std::memory_order_release);
    return;
  }

  while (true) {
    std::deque<std::string> batch;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      cv_.wait(lk, [&]() {
          return !queue_.empty() || stop_requested_.load(std::memory_order_acquire);
        });
      batch.swap(queue_);
    }
    for (const auto & line : batch) {
      ofs.write(line.data(), static_cast<std::streamsize>(line.size()));
    }
    if (!batch.empty()) {
      ofs.flush();
    }
    if (stop_requested_.load(std::memory_order_acquire)) {
      std::lock_guard<std::mutex> lk(mtx_);
      if (queue_.empty()) {
        break;
      }
    }
  }
  ofs.flush();
}

}  // namespace sloc
