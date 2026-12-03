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

#include "scan_slam/governor/proc_monitor.hpp"

#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <utility>

namespace sloc::gov
{

namespace
{

bool is_all_digits(const std::string & s)
{
  if (s.empty()) {return false;}
  for (char ch : s) {
    if (!std::isdigit(static_cast<unsigned char>(ch))) {return false;}
  }
  return true;
}

std::string read_first_line_trimmed(const std::filesystem::path & p)
{
  std::ifstream ifs(p);
  if (!ifs.is_open()) {return "";}
  std::string line;
  std::getline(ifs, line);
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
    line.pop_back();
  }
  return line;
}

double read_vm_rss_mb(const std::filesystem::path & status_path)
{
  std::ifstream ifs(status_path);
  if (!ifs.is_open()) {return 0.0;}
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.compare(0, 6, "VmRSS:") == 0) {
      std::istringstream iss(line.substr(6));
      double kb = 0.0;
      if (iss >> kb) {return kb / 1024.0;}
    }
  }
  return 0.0;
}

bool read_thread_cpu_ticks(
  const std::filesystem::path & stat_path, std::uint64_t & ticks_out)
{
  std::ifstream ifs(stat_path);
  if (!ifs.is_open()) {return false;}
  std::string line;
  if (!std::getline(ifs, line)) {return false;}
  const auto rparen = line.rfind(')');
  if (rparen == std::string::npos || rparen + 2 >= line.size()) {return false;}
  std::istringstream iss(line.substr(rparen + 2));
  // After ") ": field 3 is state, field 14 is utime (index 11), field 15 is stime (index 12)
  std::string tok;
  std::uint64_t utime = 0;
  std::uint64_t stime = 0;
  for (int idx = 0; idx <= 12; ++idx) {
    if (!(iss >> tok)) {return false;}
    if (idx == 11) {utime = std::stoull(tok);}
    if (idx == 12) {stime = std::stoull(tok);}
  }
  ticks_out = utime + stime;
  return true;
}

bool matches_any(
  const std::string & name, const std::vector<std::string> & patterns)
{
  for (const auto & pat : patterns) {
    if (!pat.empty() && name.find(pat) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

ProcMonitor::ProcMonitor(std::string proc_root, std::string thermal_root)
: proc_root_(std::move(proc_root)), thermal_root_(std::move(thermal_root))
{
}

bool ProcMonitor::read_total_cpu_ticks(
  std::uint64_t & total, std::uint64_t & idle) const
{
  std::ifstream ifs(std::filesystem::path(proc_root_) / "stat");
  if (!ifs.is_open()) {return false;}
  std::string label;
  if (!(ifs >> label) || label != "cpu") {return false;}
  std::uint64_t vals[8] = {0};
  int count = 0;
  for (int i = 0; i < 8 && (ifs >> vals[i]); ++i) {
    ++count;
  }
  if (count < 4) {return false;}
  total = 0;
  for (int i = 0; i < count; ++i) {
    total += vals[i];
  }
  idle = vals[3] + (count > 4 ? vals[4] : 0u);
  return true;
}

double ProcMonitor::read_max_thermal_c(bool & valid) const
{
  namespace fs = std::filesystem;
  valid = false;
  double max_c = -1000.0;
  std::error_code ec;
  if (!fs::exists(thermal_root_, ec) || !fs::is_directory(thermal_root_, ec)) {
    return 0.0;
  }
  for (const auto & entry : fs::directory_iterator(thermal_root_, ec)) {
    const std::string name = entry.path().filename().string();
    if (name.compare(0, 12, "thermal_zone") != 0) {continue;}
    std::ifstream ifs(entry.path() / "temp");
    if (!ifs.is_open()) {continue;}
    double raw = 0.0;
    if (ifs >> raw) {
      // Linux thermal sysfs 通常以毫摄氏度（如 62500 = 62.5°C）表示
      const double c = (raw > 200.0) ? (raw / 1000.0) : raw;
      if (c > -40.0 && c < 150.0) {
        max_c = std::max(max_c, c);
        valid = true;
      }
    }
  }
  return valid ? max_c : 0.0;
}

SystemSnapshot ProcMonitor::sample(
  double now_s, const std::vector<std::string> & match_patterns, int target_pid)
{
  namespace fs = std::filesystem;
  SystemSnapshot snap;
  snap.stamp_s = now_s;
  snap.max_temp_c = read_max_thermal_c(snap.temp_valid);

  std::uint64_t total = 0;
  std::uint64_t idle = 0;
  if (read_total_cpu_ticks(total, idle)) {
    if (has_prev_sys_ && total > prev_total_ticks_) {
      const std::uint64_t dtot = total - prev_total_ticks_;
      const std::uint64_t didle =
        (idle >= prev_idle_ticks_) ? (idle - prev_idle_ticks_) : 0u;
      const double busy = static_cast<double>(dtot > didle ? (dtot - didle) : 0u);
      snap.system_cpu_pct = std::clamp(
        100.0 * busy / static_cast<double>(dtot), 0.0, 100.0);
    }
    prev_total_ticks_ = total;
    prev_idle_ticks_ = idle;
    has_prev_sys_ = true;
  }

  const double dt_s = (prev_stamp_s_ > 0.0 && now_s > prev_stamp_s_) ?
    (now_s - prev_stamp_s_) : 0.0;
  const auto clk_tck_raw = ::sysconf(_SC_CLK_TCK);
  const double clk_tck = clk_tck_raw > 0 ? static_cast<double>(clk_tck_raw) : 100.0;

  std::unordered_map<int, std::uint64_t> next_ticks;
  std::error_code ec;
  std::vector<fs::path> candidate_pids;
  if (target_pid > 0) {
    const fs::path sp = fs::path(proc_root_) / std::to_string(target_pid);
    if (fs::exists(sp, ec) && fs::is_directory(sp, ec)) {
      candidate_pids.push_back(sp);
    }
  } else if (fs::exists(proc_root_, ec) && fs::is_directory(proc_root_, ec)) {
    for (const auto & pentry : fs::directory_iterator(proc_root_, ec)) {
      if (!pentry.is_directory(ec)) {continue;}
      const std::string pid_str = pentry.path().filename().string();
      if (is_all_digits(pid_str)) {
        candidate_pids.push_back(pentry.path());
      }
    }
  }
  for (const auto & ppath : candidate_pids) {
    {
      const std::string pid_str = ppath.filename().string();
      const int pid = std::stoi(pid_str);
      const std::string pcomm = read_first_line_trimmed(ppath / "comm");
      if (pcomm.empty()) {continue;}
      const bool proc_matched = matches_any(pcomm, match_patterns);

      ProcessSample ps;
      ps.pid = pid;
      ps.comm = pcomm;

      const fs::path task_dir = ppath / "task";
      if (fs::exists(task_dir, ec) && fs::is_directory(task_dir, ec)) {
        for (const auto & tentry : fs::directory_iterator(task_dir, ec)) {
          if (!tentry.is_directory(ec)) {continue;}
          const std::string tid_str = tentry.path().filename().string();
          if (!is_all_digits(tid_str)) {continue;}
          const int tid = std::stoi(tid_str);
          const std::string tcomm = read_first_line_trimmed(tentry.path() / "comm");
          if (!proc_matched && !matches_any(tcomm, match_patterns)) {continue;}
          ThreadSample ts;
          ts.pid = pid;
          ts.tid = tid;
          ts.proc_comm = pcomm;
          ts.thread_comm = tcomm.empty() ? pcomm : tcomm;
          if (read_thread_cpu_ticks(tentry.path() / "stat", ts.cpu_ticks)) {
            next_ticks[tid] = ts.cpu_ticks;
            auto it = prev_thread_ticks_.find(tid);
            if (it != prev_thread_ticks_.end() && dt_s > 0.0 &&
              ts.cpu_ticks >= it->second)
            {
              const double dticks = static_cast<double>(ts.cpu_ticks - it->second);
              ts.cpu_pct = 100.0 * (dticks / clk_tck) / dt_s;
            }
          }
          ps.threads.push_back(std::move(ts));
        }
      }
      if (proc_matched || !ps.threads.empty()) {
        ps.rss_mb = read_vm_rss_mb(ppath / "status");
        snap.processes.push_back(std::move(ps));
      }
    }
  }

  prev_thread_ticks_ = std::move(next_ticks);
  prev_stamp_s_ = now_s;
  return snap;
}

}  // namespace sloc::gov
