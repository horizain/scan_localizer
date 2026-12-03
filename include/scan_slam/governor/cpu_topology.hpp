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
#include <vector>

namespace sloc::gov
{

enum class WorkloadRole
{
  kRealtime,    // 定位主链路、底盘控制、安全看门狗（优先大核）
  kNavigation,  // 规划与代价地图（平衡核或全核）
  kBackground,  // 全局重定位、黑匣子落盘、录制、业务上报（优先小核）
  kAll          // 全部在线核
};

struct CpuCoreInfo
{
  int id{0};
  bool online{true};
  int capacity{0};          // sysfs cpu_capacity (ARM big.LITTLE)
  std::uint64_t max_khz{0};  // cpufreq/cpuinfo_max_freq fallback
  bool is_big{false};
};

struct CpuTopology
{
  std::vector<CpuCoreInfo> cores;
  std::vector<int> all_online;
  std::vector<int> big_cores;
  std::vector<int> little_cores;
  bool heterogeneous{false};

  std::vector<int> cores_for_role(WorkloadRole role) const;
  static std::string format_cpuset(const std::vector<int> & cpu_ids);
};

// 自动探测 Linux CPU 拓扑（sysfs_root 可注入，便于离线单测模拟 RK3399/RK3588/x86）
CpuTopology detect_cpu_topology(
  const std::string & sysfs_cpu_root = "/sys/devices/system/cpu");

const char * role_name(WorkloadRole role);

}  // namespace sloc::gov
