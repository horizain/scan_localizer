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

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "scan_slam/governor/cgroup_controller.hpp"
#include "scan_slam/governor/cpu_topology.hpp"
#include "scan_slam/governor/policy_engine.hpp"
#include "scan_slam/governor/proc_monitor.hpp"

namespace sloc::gov
{

struct ThreadRule
{
  std::string pattern;  // 进程名或线程名子串匹配（如 "scan_localizer", "sloc_global"）
  WorkloadRole role{WorkloadRole::kBackground};
  int nice_value{0};
  double rss_limit_mb{0.0};  // >0 时覆盖默认进程 RSS 上限
};

struct GovernorConfig
{
  std::string sysfs_cpu_root{"/sys/devices/system/cpu"};
  std::string proc_root{"/proc"};
  std::string thermal_root{"/sys/class/thermal"};
  std::string cgroup_root{"/sys/fs/cgroup/robot_governor"};
  bool dry_run{false};
  bool only_current_process{true};  // 嵌入式默认仅治理本进程线程，降低 >95% /proc 扫描开销
  int interval_ms{1000};
  PolicyConfig policy{};
  std::vector<ThreadRule> rules{
    {"sloc_match", WorkloadRole::kRealtime, -5, 512.0},
    {"smap_match", WorkloadRole::kRealtime, -5, 512.0},
    {"scan_localizer", WorkloadRole::kRealtime, -5, 512.0},
    {"scan_mapper", WorkloadRole::kRealtime, -5, 512.0},
    {"sloc_global", WorkloadRole::kBackground, 10, 0.0},
    {"smap_loop", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_loop", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_blackbox", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_bb", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_rec", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_ipc", WorkloadRole::kBackground, 10, 0.0},
    {"sloc_gov", WorkloadRole::kBackground, 10, 0.0},
    {"smap_mapbuild", WorkloadRole::kBackground, 10, 0.0},
    {"smap_patch", WorkloadRole::kBackground, 10, 0.0},
    {"controller_serv", WorkloadRole::kRealtime, -5, 512.0},
    {"planner_server", WorkloadRole::kNavigation, 0, 768.0},
    {"rosbag2", WorkloadRole::kBackground, 10, 512.0},
  };
};

struct GovernorStatus
{
  double stamp_s{0.0};
  GovernorState state{GovernorState::kNormal};
  double system_cpu_pct{0.0};
  double max_temp_c{0.0};
  bool temp_valid{false};
  int bg_cpu_max_pct{50};
  int shed_level{0};
  bool cgroup_active{false};
  std::size_t managed_threads{0};
  std::vector<AnomalyEvent> anomalies;
};

class ResourceGovernor {
public:
  using ShedCallback = std::function<void(int shed_level, GovernorState state)>;
  using AnomalyCallback = std::function<void(const std::vector<AnomalyEvent> & anomalies)>;

  explicit ResourceGovernor(GovernorConfig cfg = {});
  ~ResourceGovernor();

  ResourceGovernor(const ResourceGovernor &) = delete;
  ResourceGovernor & operator=(const ResourceGovernor &) = delete;

  void set_shed_callback(ShedCallback cb);
  void set_anomaly_callback(AnomalyCallback cb);

  // 执行单次采样、策略评估与资源治理（可由外部定时器或测试确定性驱动）
  GovernorStatus tick(double now_s);

  void start();
  void stop();

  const CpuTopology & topology() const {return topo_;}
  GovernorStatus last_status() const;

private:
  void apply_pool_configs(int bg_cpu_max_pct);
  void run_loop();
  const ThreadRule * match_rule(
    const std::string & proc_comm, const std::string & thread_comm) const;

  GovernorConfig cfg_;
  CpuTopology topo_;
  ProcMonitor monitor_;
  CgroupController cgroup_;
  PolicyEngine policy_;

  mutable std::mutex mtx_;
  GovernorStatus last_status_{};
  ShedCallback shed_cb_;
  AnomalyCallback anomaly_cb_;
  int last_bg_pct_{-1};
  std::unordered_map<int, WorkloadRole> pinned_tids_;

  std::mutex stop_mtx_;
  std::condition_variable stop_cv_;
  std::atomic<bool> running_{false};
  std::thread worker_;
};

}  // namespace sloc::gov
