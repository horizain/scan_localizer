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

#include "scan_slam/governor/cpu_topology.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

namespace sloc::gov
{

namespace
{

bool read_uint64_file(const std::filesystem::path & p, std::uint64_t & out)
{
  std::ifstream ifs(p);
  if (!ifs.is_open()) {return false;}
  std::uint64_t val = 0;
  if (!(ifs >> val)) {return false;}
  out = val;
  return true;
}

bool parse_cpu_dir_id(const std::string & name, int & id_out)
{
  if (name.size() < 4 || name.compare(0, 3, "cpu") != 0) {return false;}
  for (std::size_t i = 3; i < name.size(); ++i) {
    if (!std::isdigit(static_cast<unsigned char>(name[i]))) {return false;}
  }
  try {
    id_out = std::stoi(name.substr(3));
    return id_out >= 0;
  } catch (...) {
    return false;
  }
}

}  // namespace

std::vector<int> CpuTopology::cores_for_role(WorkloadRole role) const
{
  if (all_online.empty()) {return {};}
  if (role == WorkloadRole::kAll) {return all_online;}
  if (!heterogeneous) {
    // 同构多核（如 RPi4 / 4 核 x86）：核数 >= 4 时为后台保留最后 1~2 个核
    if (role == WorkloadRole::kBackground && all_online.size() >= 4u) {
      const std::size_t n_bg = std::max<std::size_t>(1u, all_online.size() / 4u);
      return std::vector<int>(all_online.end() - static_cast<std::ptrdiff_t>(n_bg),
               all_online.end());
    }
    if (role == WorkloadRole::kRealtime && all_online.size() >= 4u) {
      const std::size_t n_bg = std::max<std::size_t>(1u, all_online.size() / 4u);
      return std::vector<int>(all_online.begin(),
               all_online.end() - static_cast<std::ptrdiff_t>(n_bg));
    }
    return all_online;
  }
  if (role == WorkloadRole::kRealtime) {
    return !big_cores.empty() ? big_cores : all_online;
  }
  if (role == WorkloadRole::kBackground) {
    return !little_cores.empty() ? little_cores : all_online;
  }
  return all_online;
}

std::string CpuTopology::format_cpuset(const std::vector<int> & cpu_ids)
{
  if (cpu_ids.empty()) {return "";}
  std::vector<int> sorted = cpu_ids;
  std::sort(sorted.begin(), sorted.end());
  sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());

  std::ostringstream oss;
  std::size_t i = 0;
  while (i < sorted.size()) {
    std::size_t j = i;
    while (j + 1 < sorted.size() && sorted[j + 1] == sorted[j] + 1) {
      ++j;
    }
    if (i > 0) {oss << ",";}
    if (j > i) {
      oss << sorted[i] << "-" << sorted[j];
    } else {
      oss << sorted[i];
    }
    i = j + 1;
  }
  return oss.str();
}

CpuTopology detect_cpu_topology(const std::string & sysfs_cpu_root)
{
  namespace fs = std::filesystem;
  CpuTopology topo;
  std::error_code ec;
  if (fs::exists(sysfs_cpu_root, ec) && fs::is_directory(sysfs_cpu_root, ec)) {
    for (const auto & entry : fs::directory_iterator(sysfs_cpu_root, ec)) {
      if (!entry.is_directory(ec)) {continue;}
      int id = -1;
      if (!parse_cpu_dir_id(entry.path().filename().string(), id)) {continue;}
      CpuCoreInfo info;
      info.id = id;
      std::uint64_t online_val = 1;
      if (read_uint64_file(entry.path() / "online", online_val)) {
        info.online = (online_val != 0);
      }
      std::uint64_t cap = 0;
      if (read_uint64_file(entry.path() / "cpu_capacity", cap)) {
        info.capacity = static_cast<int>(cap);
      }
      std::uint64_t khz = 0;
      if (read_uint64_file(entry.path() / "cpufreq" / "cpuinfo_max_freq", khz)) {
        info.max_khz = khz;
      }
      topo.cores.push_back(info);
    }
  }

  std::sort(
    topo.cores.begin(), topo.cores.end(),
    [](const CpuCoreInfo & a, const CpuCoreInfo & b) {return a.id < b.id;});

  // 回退：若 sysfs 不可读，按 hardware_concurrency 生成同构拓扑
  if (topo.cores.empty()) {
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    for (unsigned i = 0; i < hw; ++i) {
      CpuCoreInfo info;
      info.id = static_cast<int>(i);
      info.online = true;
      topo.cores.push_back(info);
    }
  }

  // 优先用 cpu_capacity 判定大小核，其次回退 cpuinfo_max_freq
  int min_cap = 0;
  int max_cap = 0;
  bool has_cap = false;
  std::uint64_t min_khz = 0;
  std::uint64_t max_khz = 0;
  bool has_khz = false;

  for (const auto & c : topo.cores) {
    if (!c.online) {continue;}
    topo.all_online.push_back(c.id);
    if (c.capacity > 0) {
      if (!has_cap) {
        min_cap = max_cap = c.capacity;
        has_cap = true;
      } else {
        min_cap = std::min(min_cap, c.capacity);
        max_cap = std::max(max_cap, c.capacity);
      }
    }
    if (c.max_khz > 0) {
      if (!has_khz) {
        min_khz = max_khz = c.max_khz;
        has_khz = true;
      } else {
        min_khz = std::min(min_khz, c.max_khz);
        max_khz = std::max(max_khz, c.max_khz);
      }
    }
  }

  const bool cap_hetero = has_cap && (max_cap > min_cap);
  const bool khz_hetero = !cap_hetero && has_khz && (max_khz > min_khz);
  topo.heterogeneous = cap_hetero || khz_hetero;

  for (auto & c : topo.cores) {
    if (!c.online) {continue;}
    if (cap_hetero) {
      const int mid = min_cap + (max_cap - min_cap) / 2;
      c.is_big = (c.capacity > mid);
    } else if (khz_hetero) {
      const std::uint64_t mid = min_khz + (max_khz - min_khz) / 2;
      c.is_big = (c.max_khz > mid);
    } else {
      c.is_big = true;
    }
    if (topo.heterogeneous) {
      if (c.is_big) {
        topo.big_cores.push_back(c.id);
      } else {
        topo.little_cores.push_back(c.id);
      }
    }
  }
  return topo;
}

const char * role_name(WorkloadRole role)
{
  switch (role) {
    case WorkloadRole::kRealtime:
      return "rt";
    case WorkloadRole::kNavigation:
      return "nav";
    case WorkloadRole::kBackground:
      return "bg";
    case WorkloadRole::kAll:
      return "all";
  }
  return "bg";
}

}  // namespace sloc::gov
