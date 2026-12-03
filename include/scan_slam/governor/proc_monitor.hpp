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

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace sloc::gov
{

struct ThreadSample
{
  int pid{0};
  int tid{0};
  std::string proc_comm;
  std::string thread_comm;
  std::uint64_t cpu_ticks{0};
  double cpu_pct{0.0};
};

struct ProcessSample
{
  int pid{0};
  std::string comm;
  double rss_mb{0.0};
  std::vector<ThreadSample> threads;
};

struct SystemSnapshot
{
  double stamp_s{0.0};
  double system_cpu_pct{0.0};
  double max_temp_c{0.0};
  bool temp_valid{false};
  std::vector<ProcessSample> processes;
};

class ProcMonitor {
public:
  ProcMonitor(
    std::string proc_root = "/proc",
    std::string thermal_root = "/sys/class/thermal");

  // 采样系统总 CPU、SoC 最高温度，以及命中前缀/子串过滤条件的进程与线程
  SystemSnapshot sample(
    double now_s,
    const std::vector<std::string> & match_patterns,
    int target_pid = -1);

  double read_max_thermal_c(bool & valid) const;

private:
  bool read_total_cpu_ticks(std::uint64_t & total, std::uint64_t & idle) const;

  std::string proc_root_;
  std::string thermal_root_;
  bool has_prev_sys_{false};
  std::uint64_t prev_total_ticks_{0};
  std::uint64_t prev_idle_ticks_{0};
  double prev_stamp_s_{0.0};
  std::unordered_map<int, std::uint64_t> prev_thread_ticks_;
};

}  // namespace sloc::gov
