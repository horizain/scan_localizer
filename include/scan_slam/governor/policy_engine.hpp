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

#include <string>
#include <unordered_map>
#include <vector>

#include "scan_slam/governor/proc_monitor.hpp"

namespace sloc::gov
{

enum class GovernorState
{
  kNormal,
  kThermalThrottle,
  kOverloadShedding
};

struct PolicyConfig
{
  double cpu_high_pct{85.0};
  double cpu_low_pct{65.0};
  double temp_high_c{80.0};
  double temp_low_c{72.0};
  double enter_hold_s{5.0};   // 持续超阈值 N 秒才升级状态（防瞬时尖峰抖动）
  double exit_hold_s{10.0};   // 持续回落 N 秒才恢复 NORMAL（迟滞防震荡）

  int bg_cpu_max_normal_pct{50};
  int bg_cpu_max_throttle_pct{25};
  int bg_cpu_max_shed_pct{15};

  // 异常线程/内存看门狗阈值
  double runaway_thread_cpu_pct{95.0};
  int runaway_consecutive_ticks{10};
  double max_process_rss_mb{512.0};
};

struct AnomalyEvent
{
  int pid{0};
  int tid{0};
  std::string name;
  std::string reason;
  double value{0.0};
};

struct PolicyDecision
{
  GovernorState state{GovernorState::kNormal};
  bool state_changed{false};
  int bg_cpu_max_pct{50};
  int shed_level{0};  // 0=正常, 1=压制后台池, 2=建议业务降载（如提高 scan_subsample）
  std::vector<AnomalyEvent> anomalies;
};

class PolicyEngine {
public:
  explicit PolicyEngine(PolicyConfig cfg = {});

  PolicyDecision evaluate(const SystemSnapshot & snap);
  GovernorState state() const {return state_;}
  const PolicyConfig & config() const {return cfg_;}

private:
  PolicyConfig cfg_;
  GovernorState state_{GovernorState::kNormal};
  double high_since_s_{-1.0};
  double low_since_s_{-1.0};
  std::unordered_map<int, int> runaway_streaks_;
};

const char * governor_state_name(GovernorState st);

}  // namespace sloc::gov
