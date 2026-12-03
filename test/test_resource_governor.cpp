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

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "scan_slam/governor/cgroup_controller.hpp"
#include "scan_slam/governor/cpu_topology.hpp"
#include "scan_slam/governor/governor.hpp"
#include "scan_slam/governor/policy_engine.hpp"
#include "scan_slam/localizer/localizer_pipeline.hpp"
#include "scan_slam/mapper/mapper_pipeline.hpp"

namespace
{

namespace fs = std::filesystem;

void write_text_file(const fs::path & p, const std::string & content)
{
  fs::create_directories(p.parent_path());
  std::ofstream ofs(p);
  ofs << content;
}

TEST(ResourceGovernorTest, DetectsHeterogeneousRk3399Topology)
{
  const fs::path root = fs::temp_directory_path() / "sloc_gov_topo_rk3399";
  fs::remove_all(root);
  for (int i = 0; i < 4; ++i) {
    write_text_file(root / ("cpu" + std::to_string(i)) / "cpu_capacity", "446\n");
  }
  for (int i = 4; i < 6; ++i) {
    write_text_file(root / ("cpu" + std::to_string(i)) / "cpu_capacity", "1024\n");
  }

  const auto topo = sloc::gov::detect_cpu_topology(root.string());
  EXPECT_TRUE(topo.heterogeneous);
  EXPECT_EQ(topo.big_cores.size(), 2u);
  EXPECT_EQ(topo.little_cores.size(), 4u);
  EXPECT_EQ(topo.cores_for_role(sloc::gov::WorkloadRole::kRealtime), topo.big_cores);
  EXPECT_EQ(topo.cores_for_role(sloc::gov::WorkloadRole::kBackground), topo.little_cores);
  fs::remove_all(root);
}

TEST(ResourceGovernorTest, PolicyEngineHysteresisAndAnomalyWatchdog)
{
  sloc::gov::PolicyConfig pcfg;
  pcfg.cpu_high_pct = 85.0;
  pcfg.cpu_low_pct = 65.0;
  pcfg.temp_high_c = 80.0;
  pcfg.temp_low_c = 72.0;
  pcfg.enter_hold_s = 5.0;
  pcfg.exit_hold_s = 10.0;
  pcfg.runaway_thread_cpu_pct = 95.0;
  pcfg.runaway_consecutive_ticks = 2;
  pcfg.max_process_rss_mb = 256.0;

  sloc::gov::PolicyEngine eng(pcfg);
  sloc::gov::SystemSnapshot snap;
  snap.temp_valid = true;
  snap.max_temp_c = 84.0;
  snap.system_cpu_pct = 90.0;

  // 持续超过 enter_hold_s 后进入 OVERLOAD_SHEDDING
  snap.stamp_s = 10.0;
  auto dec = eng.evaluate(snap);
  EXPECT_EQ(dec.state, sloc::gov::GovernorState::kNormal);

  snap.stamp_s = 16.0;
  dec = eng.evaluate(snap);
  EXPECT_EQ(dec.state, sloc::gov::GovernorState::kOverloadShedding);
  EXPECT_TRUE(dec.state_changed);
  EXPECT_EQ(dec.shed_level, 2);

  // 注入 RSS 超限与单线程死循环
  sloc::gov::ProcessSample ps;
  ps.pid = 1234;
  ps.comm = "scan_mapper";
  ps.rss_mb = 300.0;
  sloc::gov::ThreadSample ts;
  ts.pid = 1234;
  ts.tid = 1235;
  ts.thread_comm = "smap_loop";
  ts.cpu_pct = 99.0;
  ps.threads.push_back(ts);
  snap.processes.push_back(ps);

  snap.stamp_s = 17.0;
  dec = eng.evaluate(snap);
  EXPECT_GE(dec.anomalies.size(), 1u);
  snap.stamp_s = 18.0;
  dec = eng.evaluate(snap);
  EXPECT_GE(dec.anomalies.size(), 2u);

  // 回落并保持超过 exit_hold_s 恢复 NORMAL
  snap.processes.clear();
  snap.max_temp_c = 60.0;
  snap.system_cpu_pct = 40.0;
  snap.stamp_s = 20.0;
  (void)eng.evaluate(snap);
  snap.stamp_s = 31.0;
  dec = eng.evaluate(snap);
  EXPECT_EQ(dec.state, sloc::gov::GovernorState::kNormal);
  EXPECT_TRUE(dec.state_changed);
}

TEST(ResourceGovernorTest, DryRunTickAndInstantStopWithCurrentProcessScope)
{
  sloc::gov::GovernorConfig cfg;
  cfg.dry_run = true;
  cfg.only_current_process = true;
  cfg.interval_ms = 5000;

  sloc::gov::ResourceGovernor gov(cfg);
  const auto st = gov.tick(1.0);
  EXPECT_EQ(st.state, sloc::gov::GovernorState::kNormal);
  EXPECT_FALSE(st.cgroup_active);

  gov.start();
  const auto t0 = std::chrono::steady_clock::now();
  gov.stop();
  const double stop_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t0).count();
  // condition_variable 唤醒退出应远快于 5000ms interval
  EXPECT_LT(stop_ms, 500.0);
}

TEST(ResourceGovernorTest, PipelinesDefaultEnabledAndConfigurableOff)
{
  // 默认开启
  {
    sloc::MapperPipelineConfig mcfg;
    mcfg.governor.dry_run = true;
    EXPECT_TRUE(mcfg.enable_resource_governor);
    sloc::MapperPipeline mpipe(mcfg);
    EXPECT_TRUE(mpipe.diagnostics().governor_enabled);
    EXPECT_EQ(mpipe.active_shed_level(), 0);
    mpipe.set_active_shed_level_for_test(2);
    EXPECT_EQ(mpipe.active_shed_level(), 2);
  }
  {
    sloc::PipelineConfig lcfg;
    lcfg.governor.dry_run = true;
    EXPECT_TRUE(lcfg.enable_resource_governor);
    sloc::LocalizerPipeline lpipe(lcfg);
    EXPECT_TRUE(lpipe.diagnostics_snapshot().governor_enabled);
  }
  // 可显式关闭
  {
    sloc::MapperPipelineConfig mcfg;
    mcfg.enable_resource_governor = false;
    sloc::MapperPipeline mpipe(mcfg);
    EXPECT_FALSE(mpipe.diagnostics().governor_enabled);
  }
  {
    sloc::PipelineConfig lcfg;
    lcfg.enable_resource_governor = false;
    sloc::LocalizerPipeline lpipe(lcfg);
    EXPECT_FALSE(lpipe.diagnostics_snapshot().governor_enabled);
  }
}

}  // namespace
