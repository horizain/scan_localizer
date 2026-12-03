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

#include "scan_slam/governor/policy_engine.hpp"

#include <unordered_set>

namespace sloc::gov
{

PolicyEngine::PolicyEngine(PolicyConfig cfg)
: cfg_(cfg) {}

PolicyDecision PolicyEngine::evaluate(const SystemSnapshot & snap)
{
  PolicyDecision dec;
  const GovernorState prev = state_;
  const double t = snap.stamp_s;

  const bool temp_high = snap.temp_valid && (snap.max_temp_c >= cfg_.temp_high_c);
  const bool cpu_high = (snap.system_cpu_pct >= cfg_.cpu_high_pct);
  const bool is_high = temp_high || cpu_high;

  const bool temp_low = !snap.temp_valid || (snap.max_temp_c <= cfg_.temp_low_c);
  const bool cpu_low = (snap.system_cpu_pct <= cfg_.cpu_low_pct);
  const bool is_low = temp_low && cpu_low;

  if (is_high) {
    low_since_s_ = -1.0;
    if (high_since_s_ < 0.0) {high_since_s_ = t;}
    if ((t - high_since_s_) >= cfg_.enter_hold_s) {
      if (temp_high && cpu_high) {
        state_ = GovernorState::kOverloadShedding;
      } else if (temp_high) {
        state_ = GovernorState::kThermalThrottle;
      } else {
        state_ = GovernorState::kOverloadShedding;
      }
    }
  } else if (is_low) {
    high_since_s_ = -1.0;
    if (state_ != GovernorState::kNormal) {
      if (low_since_s_ < 0.0) {low_since_s_ = t;}
      if ((t - low_since_s_) >= cfg_.exit_hold_s) {
        state_ = GovernorState::kNormal;
        low_since_s_ = -1.0;
      }
    }
  } else {
    // 迟滞死区内：保持当前状态，重置单侧计时器避免抖动
    high_since_s_ = -1.0;
    low_since_s_ = -1.0;
  }

  dec.state = state_;
  dec.state_changed = (state_ != prev);
  if (state_ == GovernorState::kNormal) {
    dec.bg_cpu_max_pct = cfg_.bg_cpu_max_normal_pct;
    dec.shed_level = 0;
  } else if (state_ == GovernorState::kThermalThrottle) {
    dec.bg_cpu_max_pct = cfg_.bg_cpu_max_throttle_pct;
    dec.shed_level = 1;
  } else {
    dec.bg_cpu_max_pct = cfg_.bg_cpu_max_shed_pct;
    dec.shed_level = 2;
  }

  // 异常看门狗：死循环线程 + 进程 RSS 泄漏检测
  std::unordered_set<int> alive_tids;
  for (const auto & proc : snap.processes) {
    if (cfg_.max_process_rss_mb > 0.0 && proc.rss_mb > cfg_.max_process_rss_mb) {
      AnomalyEvent ev;
      ev.pid = proc.pid;
      ev.tid = proc.pid;
      ev.name = proc.comm;
      ev.reason = "RSS_LIMIT_EXCEEDED";
      ev.value = proc.rss_mb;
      dec.anomalies.push_back(ev);
    }
    for (const auto & th : proc.threads) {
      alive_tids.insert(th.tid);
      if (th.cpu_pct >= cfg_.runaway_thread_cpu_pct) {
        const int streak = ++runaway_streaks_[th.tid];
        if (streak >= cfg_.runaway_consecutive_ticks) {
          AnomalyEvent ev;
          ev.pid = th.pid;
          ev.tid = th.tid;
          ev.name = th.thread_comm;
          ev.reason = "RUNAWAY_THREAD_CPU";
          ev.value = th.cpu_pct;
          dec.anomalies.push_back(ev);
        }
      } else {
        runaway_streaks_[th.tid] = 0;
      }
    }
  }
  for (auto it = runaway_streaks_.begin(); it != runaway_streaks_.end(); ) {
    if (alive_tids.find(it->first) == alive_tids.end()) {
      it = runaway_streaks_.erase(it);
    } else {
      ++it;
    }
  }
  return dec;
}

const char * governor_state_name(GovernorState st)
{
  switch (st) {
    case GovernorState::kNormal:
      return "NORMAL";
    case GovernorState::kThermalThrottle:
      return "THERMAL_THROTTLE";
    case GovernorState::kOverloadShedding:
      return "OVERLOAD_SHEDDING";
  }
  return "UNKNOWN";
}

}  // namespace sloc::gov
