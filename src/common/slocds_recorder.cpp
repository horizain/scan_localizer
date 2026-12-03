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

#ifdef __unix__
#include <fcntl.h>
#include <unistd.h>
#endif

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
#include "scan_slam/common/version.hpp"

namespace sloc
{
namespace
{

std::string sanitize_single_line(const std::string & in)
{
  std::string out;
  out.reserve(in.size());
  for (char c : in) {
    const unsigned char u = static_cast<unsigned char>(c);
    if (u == '\r' || u == '\n' || u == '\t') {
      out.push_back(' ');
    } else if (u >= 0x20u) {
      out.push_back(c);
    }
  }
  return out;
}

double finite_or_zero(double v)
{
  return std::isfinite(v) ? v : 0.0;
}

void fsync_path_best_effort(const std::string & path)
{
#ifdef __unix__
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    (void)::fsync(fd);
    ::close(fd);
  }
#else
  (void)path;
#endif
}

}  // namespace

SlocdsRecorder::SlocdsRecorder(std::size_t max_queued_lines)
: max_queued_lines_(std::max<std::size_t>(64u, max_queued_lines))
{
}

SlocdsRecorder::~SlocdsRecorder()
{
  stop();
}

bool SlocdsRecorder::start(
  const std::string & path,
  std::string & err,
  std::size_t max_file_bytes,
  std::size_t max_rotated_files)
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
  const std::string header = std::string("# SLOCDS_V2 version=") + version_string() + "\n";
  {
    std::ofstream probe(path, std::ios::out | std::ios::trunc);
    if (!probe.is_open()) {
      err = "SlocdsRecorder::start: cannot open output file: " + path;
      return false;
    }
    probe.write(header.data(), static_cast<std::streamsize>(header.size()));
    probe.flush();
    if (!probe.good()) {
      err = "SlocdsRecorder::start: failed writing header to: " + path;
      return false;
    }
  }

  {
    std::lock_guard<std::mutex> lk(mtx_);
    queue_.clear();
    cached_metas_.clear();
    output_path_ = path;
  }
  recorded_scans_.store(0u, std::memory_order_relaxed);
  recorded_imus_.store(0u, std::memory_order_relaxed);
  recorded_odoms_.store(0u, std::memory_order_relaxed);
  recorded_faults_.store(0u, std::memory_order_relaxed);
  dropped_records_.store(0u, std::memory_order_relaxed);
  write_errors_.store(0u, std::memory_order_relaxed);
  bytes_written_.store(header.size(), std::memory_order_relaxed);
  rotations_.store(0u, std::memory_order_relaxed);
  stop_requested_.store(false, std::memory_order_release);
  recording_.store(true, std::memory_order_release);
  writer_thread_ = std::thread(
    &SlocdsRecorder::writer_loop, this, path, max_file_bytes,
    std::max<std::size_t>(1u, max_rotated_files));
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

void SlocdsRecorder::record_meta(const std::string & key, const std::string & value)
{
  if (!recording_.load(std::memory_order_acquire) || key.empty()) {
    return;
  }
  const std::string sk = sanitize_single_line(key);
  const std::string sv = sanitize_single_line(value);
  {
    std::lock_guard<std::mutex> lk(mtx_);
    cached_metas_.emplace_back(sk, sv);
    if (queue_.size() >= max_queued_lines_) {
      dropped_records_.fetch_add(1u, std::memory_order_relaxed);
      return;
    }
    queue_.push_back("# META " + sk + "=" + sv + "\n");
  }
  cv_.notify_one();
}

void SlocdsRecorder::record_odom(
  double stamp_s, const Pose2 & odom_pose, double vx, double vy, double wz)
{
  if (!recording_.load(std::memory_order_acquire)) {
    return;
  }
  char buf[192];
  std::snprintf(
    buf, sizeof(buf), "ODOM %.6f %.6f %.6f %.6f %.4f %.4f %.4f\n",
    finite_or_zero(stamp_s), finite_or_zero(odom_pose.x),
    finite_or_zero(odom_pose.y), finite_or_zero(odom_pose.theta),
    finite_or_zero(vx), finite_or_zero(vy), finite_or_zero(wz));
  recorded_odoms_.fetch_add(1u, std::memory_order_relaxed);
  enqueue_line(std::string(buf));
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
  const double amax = beams.back().ang;
  const double span = amax - amin;
  if (span < 1e-4) {
    return;
  }

  // 从相邻有效光束角间距的下四分位数恢复原始等角分辨率，空缺扇区填 0.0，避免门洞/盲区导致整帧角度非线性拉伸
  std::vector<double> d_angs;
  d_angs.reserve(beams.size());
  for (std::size_t i = 1; i < beams.size(); ++i) {
    const double da = beams[i].ang - beams[i - 1].ang;
    if (da > 1e-4) {
      d_angs.push_back(da);
    }
  }
  double ainc = 0.0043633;  // 默认 ~0.25 deg
  if (!d_angs.empty()) {
    const std::size_t q_idx = d_angs.size() / 4u;
    std::nth_element(
      d_angs.begin(), d_angs.begin() + static_cast<std::ptrdiff_t>(q_idx),
      d_angs.end());
    ainc = std::clamp(d_angs[q_idx], 0.001, 0.25);
  }
  constexpr std::size_t kMaxGridBins = 4096u;
  std::size_t num_bins = static_cast<std::size_t>(std::llround(span / ainc)) + 1u;
  if (num_bins < 2u) {
    num_bins = 2u;
  } else if (num_bins > kMaxGridBins) {
    num_bins = kMaxGridBins;
  }
  ainc = span / static_cast<double>(num_bins - 1u);

  std::vector<double> grid_r(num_bins, 0.0);
  std::vector<float> grid_i(has_int ? num_bins : 0u, 0.0f);
  for (const auto & b : beams) {
    const std::int64_t idx_ll = static_cast<std::int64_t>(std::llround((b.ang - amin) / ainc));
    const std::size_t idx = static_cast<std::size_t>(
      std::clamp<std::int64_t>(idx_ll, 0, static_cast<std::int64_t>(num_bins - 1u)));
    if (grid_r[idx] <= 0.0 || b.r < grid_r[idx]) {
      grid_r[idx] = b.r;
      if (has_int) {
        grid_i[idx] = b.inten;
      }
    }
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6)
      << "SCAN " << finite_or_zero(stamp_s) << " "
      << finite_or_zero(odom_pose.x) << " " << finite_or_zero(odom_pose.y) << " "
      << finite_or_zero(odom_pose.theta) << " "
      << std::setprecision(7) << amin << " " << ainc << " "
      << std::setprecision(3) << rmax << " " << num_bins;
  oss << std::setprecision(4);
  for (const double rv : grid_r) {
    oss << " " << rv;
  }
  oss << "\n";
  if (has_int) {
    oss << std::setprecision(6) << "INTENSITY " << finite_or_zero(stamp_s) << " " << num_bins
        << std::setprecision(3);
    for (const float iv : grid_i) {
      oss << " " << iv;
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
  std::snprintf(buf, sizeof(buf), "IMU %.6f %.6f\n", finite_or_zero(stamp_s), wz);
  recorded_imus_.fetch_add(1u, std::memory_order_relaxed);
  enqueue_line(std::string(buf));
}

void SlocdsRecorder::record_fault(const FaultEvent & ev)
{
  if (!recording_.load(std::memory_order_acquire) || ev.code == FaultCode::kNone) {
    return;
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6)
      << "FAULT " << finite_or_zero(ev.stamp_s) << " "
      << fault_source_name(ev.source) << " "
      << fault_severity_name(ev.severity) << " "
      << static_cast<std::uint16_t>(ev.code) << " "
      << fault_code_name(ev.code) << " "
      << std::setprecision(4) << finite_or_zero(ev.value1) << " "
      << finite_or_zero(ev.value2);
  const std::string det = sanitize_single_line(ev.detail_str());
  if (!det.empty()) {
    oss << " " << det;
  }
  oss << "\n";
  recorded_faults_.fetch_add(1u, std::memory_order_relaxed);
  enqueue_line(oss.str());
}

bool SlocdsRecorder::rotate_files(
  const std::string & path,
  std::size_t max_rotated_files,
  std::vector<std::pair<std::string, std::string>> & metas)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fsync_path_best_effort(path);
  for (std::size_t k = max_rotated_files; k >= 1u; --k) {
    const fs::path dst(path + "." + std::to_string(k));
    if (k == max_rotated_files) {
      fs::remove(dst, ec);
    }
    if (k > 1u) {
      const fs::path src(path + "." + std::to_string(k - 1u));
      if (fs::exists(src, ec) && !ec) {
        fs::rename(src, dst, ec);
      }
    } else {
      fs::rename(fs::path(path), dst, ec);
    }
  }
  {
    std::lock_guard<std::mutex> lk(mtx_);
    metas = cached_metas_;
  }
  rotations_.fetch_add(1u, std::memory_order_relaxed);
  return true;
}

void SlocdsRecorder::writer_loop(
  std::string path, std::size_t max_file_bytes, std::size_t max_rotated_files)
{
  const ScopedThreadName scoped_name("sloc_rec");
  std::ofstream ofs(path, std::ios::out | std::ios::app);
  if (!ofs.is_open()) {
    write_errors_.fetch_add(1u, std::memory_order_relaxed);
    recording_.store(false, std::memory_order_release);
    return;
  }
  std::size_t cur_file_bytes = static_cast<std::size_t>(
    bytes_written_.load(std::memory_order_relaxed));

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
      if (max_file_bytes > 0u && cur_file_bytes + line.size() > max_file_bytes &&
        cur_file_bytes > 0u)
      {
        ofs.flush();
        ofs.close();
        std::vector<std::pair<std::string, std::string>> metas;
        rotate_files(path, max_rotated_files, metas);
        ofs.open(path, std::ios::out | std::ios::trunc);
        if (!ofs.is_open()) {
          write_errors_.fetch_add(1u, std::memory_order_relaxed);
          recording_.store(false, std::memory_order_release);
          return;
        }
        cur_file_bytes = 0u;
        const std::string hdr = std::string("# SLOCDS_V2 version=") + version_string() + "\n";
        ofs.write(hdr.data(), static_cast<std::streamsize>(hdr.size()));
        cur_file_bytes += hdr.size();
        bytes_written_.fetch_add(hdr.size(), std::memory_order_relaxed);
        for (const auto & kv : metas) {
          const std::string ml = "# META " + kv.first + "=" + kv.second + "\n";
          ofs.write(ml.data(), static_cast<std::streamsize>(ml.size()));
          cur_file_bytes += ml.size();
          bytes_written_.fetch_add(ml.size(), std::memory_order_relaxed);
        }
      }
      ofs.write(line.data(), static_cast<std::streamsize>(line.size()));
      cur_file_bytes += line.size();
      bytes_written_.fetch_add(line.size(), std::memory_order_relaxed);
    }
    if (!batch.empty()) {
      ofs.flush();
      if (!ofs.good()) {
        write_errors_.fetch_add(1u, std::memory_order_relaxed);
        ofs.clear();
      }
    }
    if (stop_requested_.load(std::memory_order_acquire)) {
      std::lock_guard<std::mutex> lk(mtx_);
      if (queue_.empty()) {
        break;
      }
    }
  }
  ofs.flush();
  ofs.close();
  fsync_path_best_effort(path);
}

}  // namespace sloc
