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

#include <gtest/gtest.h>

#include <cmath>

#include "scan_slam/localizer/online_calib_monitor.hpp"

namespace
{

// 模拟真实外参偏移 (d_lx, d_ly, d_lth) 与里程计比例误差下的定位观测轨迹
sloc::Pose2 simulate_laser_pose(
  const sloc::Pose2 & true_base, const sloc::Pose2 & ext_drift)
{
  // 名义外参未更新时，匹配器输出的 nominal_base = true_base * ext_drift
  return true_base * ext_drift;
}

TEST(OnlineCalibMonitorTest, NominalRobotHasNoDriftOrAlarm)
{
  sloc::OnlineCalibConfig cfg;
  cfg.enabled = true;
  cfg.min_samples = 10;
  cfg.alarm_confirm_count = 3;
  sloc::OnlineCalibMonitor mon(cfg);

  sloc::Pose2 base(0.0, 0.0, 0.0);
  mon.update(base, base, true, 0.90, 0.85);
  for (int i = 0; i < 20; ++i) {
    base = base * sloc::Pose2(0.10, 0.0, 0.0);
    mon.update(base, base, true, 0.90, 0.85);
  }
  for (int i = 0; i < 20; ++i) {
    base = base * sloc::Pose2(0.0, 0.0, 0.10);
    mon.update(base, base, true, 0.90, 0.85);
  }

  const auto st = mon.status();
  EXPECT_NEAR(st.odom_linear_scale, 1.0, 1e-4);
  EXPECT_NEAR(st.odom_angular_scale, 1.0, 1e-4);
  EXPECT_NEAR(st.extrinsic_dx_m, 0.0, 1e-4);
  EXPECT_NEAR(st.extrinsic_dy_m, 0.0, 1e-4);
  EXPECT_NEAR(st.extrinsic_dyaw_rad, 0.0, 1e-4);
  EXPECT_EQ(st.alarm, sloc::CalibAlarm::kNone);
}

TEST(OnlineCalibMonitorTest, DetectsWheelWearAndExtrinsicLoosening)
{
  sloc::OnlineCalibConfig cfg;
  cfg.enabled = true;
  cfg.min_samples = 10;
  cfg.alarm_confirm_count = 3;
  cfg.max_odom_linear_scale_err = 0.05;
  cfg.max_odom_angular_scale_err = 0.05;
  cfg.max_extrinsic_xy_m = 0.03;
  cfg.max_extrinsic_yaw_rad = 0.025;
  sloc::OnlineCalibMonitor mon(cfg);

  const double true_lin_scale = 1.08;
  const double true_ang_scale = 0.92;
  const sloc::Pose2 ext_drift(0.05, -0.04, 0.06);  // ~3.44 deg + 64 mm

  sloc::Pose2 true_base(0.0, 0.0, 0.0);
  sloc::Pose2 odom_pose(0.0, 0.0, 0.0);
  mon.update(simulate_laser_pose(true_base, ext_drift), odom_pose, true, 0.90, 0.85);

  // 先直行采集：辨识 odom_linear_scale 与 extrinsic_dyaw
  for (int i = 0; i < 25; ++i) {
    const double dx_o = 0.10;
    odom_pose = odom_pose * sloc::Pose2(dx_o, 0.0, 0.0);
    true_base = true_base * sloc::Pose2(dx_o * true_lin_scale, 0.0, 0.0);
    mon.update(
      simulate_laser_pose(true_base, ext_drift), odom_pose, true, 0.90, 0.85);
  }
  // 再旋转采集：辨识 odom_angular_scale 与 (extrinsic_dx, extrinsic_dy)
  for (int i = 0; i < 25; ++i) {
    const double dth_o = 0.12;
    odom_pose = odom_pose * sloc::Pose2(0.0, 0.0, dth_o);
    true_base = true_base * sloc::Pose2(0.0, 0.0, dth_o * true_ang_scale);
    mon.update(
      simulate_laser_pose(true_base, ext_drift), odom_pose, true, 0.90, 0.85);
  }

  const auto st = mon.status();
  EXPECT_NEAR(st.odom_linear_scale, true_lin_scale, 0.005);
  EXPECT_NEAR(st.odom_angular_scale, true_ang_scale, 0.005);
  EXPECT_NEAR(st.extrinsic_dyaw_rad, ext_drift.theta, 0.005);
  EXPECT_NEAR(st.extrinsic_dx_m, ext_drift.x, 0.005);
  EXPECT_NEAR(st.extrinsic_dy_m, ext_drift.y, 0.005);
  EXPECT_EQ(st.alarm, sloc::CalibAlarm::kBoth);
}

TEST(OnlineCalibMonitorTest, IgnoresLowConfidenceAndTransientJumps)
{
  sloc::OnlineCalibConfig cfg;
  cfg.enabled = true;
  cfg.min_samples = 5;
  cfg.alarm_confirm_count = 3;
  sloc::OnlineCalibMonitor mon(cfg);

  sloc::Pose2 p(0.0, 0.0, 0.0);
  mon.update(p, p, true, 0.90, 0.85);
  // 注入低分与大跳变异常帧，应全部忽略且不误报
  mon.update(sloc::Pose2(5.0, 3.0, 1.2), sloc::Pose2(0.1, 0.0, 0.0), true, 0.40, 0.50);
  mon.update(sloc::Pose2(5.0, 3.0, 1.2), sloc::Pose2(0.1, 0.0, 0.0), true, 0.90, 0.85);

  const auto st = mon.status();
  EXPECT_EQ(st.linear_samples, 0u);
  EXPECT_EQ(st.angular_samples, 0u);
  EXPECT_EQ(st.alarm, sloc::CalibAlarm::kNone);
}

}  // namespace
