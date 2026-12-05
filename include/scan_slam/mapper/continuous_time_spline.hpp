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
// ============================================================================
// ContinuousTimeSe2Spline —— 轻量化 2D SE(2) 均匀三次 B-Spline 局部滑窗前端
//
// 面向低频机械 2D 雷达（10–15 Hz，单圈 70–100 ms）急转/急启停与异步双雷达场景：
//   · 利用 SO(2) 阿贝尔群可交换特性，将连续轨迹表示为 3 条解耦的均匀三次 B 样条
//     曲线 x(t), y(t), θ_unwrapped(t)，全解析闭式雅可比；
//   · 在单圈 0.1–0.3 s 局部窗口内（仅 5–6 个控制点，15–19 维小稠密矩阵，LM 耗时 < 0.5 ms）
//     联合优化：激光逐束 TSDF 残差 + 高频 IMU 陀螺角速度残差 + 先验平滑正则
//     + 可选 LiDAR–IMU 时间偏移 t_L 在线估计；
//   · 输出精修后的扫描时刻位姿与闭环无畸变点云；高频 40 Hz 雷达可通过配置关闭零开销跳过。
// ============================================================================
#include <vector>

#include "Eigen/Core"

#include "scan_slam/common/se2.hpp"
#include "scan_slam/mapper/submap_grid.hpp"

namespace sloc
{

struct ContinuousTimeConfig
{
  double knot_dt_s{0.05};              // 均匀三次 B 样条控制点时间间距 (s)
  int max_iterations{8};               // 局部滑窗 Huber-LM 最大迭代次数
  double huber_delta_m{0.05};          // 激光 TSDF 残差 Huber 门限 (m)
  double imu_weight{25.0};             // IMU 陀螺角速度残差权重
  double prior_pose_weight{8.0};       // 起始/末端先验位姿弱约束权重（防退化方向漂移）
  double smooth_weight{1.0};           // 控制点二阶差分加速度平滑正则权重
  bool estimate_time_offset{false};    // 是否在线联合估计 LiDAR–IMU 时间偏移 t_L
  double max_time_offset_s{0.05};      // 时间偏移安全限幅 ±50 ms
  int window_size{1};                  // 连续时间滑窗帧数（1=单帧；3..5=max 档多帧联合滑窗）
  double odom_vel_weight{10.0};        // 轮速车体系线速度残差权重（滑窗联合优化生效）
};

struct ContinuousTimeOdomSample
{
  double stamp_s{0.0};
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct ContinuousTimeWindowScan
{
  double stamp_s{0.0};
  Scan raw_scan{};
  std::vector<double> rel_times_s{};
  Pose2 prior_pose_in_sm{};
  int submap_id{-1};
};

struct ContinuousTimeResult
{
  bool valid{false};
  Pose2 pose_at_scan{};                // 扫描基准时刻 scan_stamp_s 处的精修位姿（子图系）
  Scan deskewed_scan{};                // 经闭环 B 样条轨迹重投影至 scan_stamp_s 的无畸变扫描
  double estimated_time_offset_s{0.0};
  int used_points{0};
  int iterations{0};
  int window_scans_used{1};
};

class ContinuousTimeSe2Spline
{
public:
  explicit ContinuousTimeSe2Spline(ContinuousTimeConfig cfg = {});

  // 在活跃子图连续 2D TSDF 上对单帧（或异步多雷达合并帧）执行闭环连续时间 B 样条联合精修
  ContinuousTimeResult optimizeScan(
    const SubmapGrid & grid,
    double scan_stamp_s,
    const Scan & raw_scan,
    const std::vector<double> & rel_times_s,
    const Pose2 & prior_pose_in_sm,
    double vx, double vy, double wz,
    double gyro_bias,
    const std::vector<ImuGyroSample> & imu_samples,
    double init_time_offset_s = 0.0) const;

  // 多帧滑窗连续时间联合优化（max 档）：在同一条 SE(2) B 样条上联合优化
  // 多帧逐束激光 TSDF + 高频 IMU 陀螺 + 轮速车体系速度 + 平滑正则，导出最新帧无畸变扫描
  ContinuousTimeResult optimizeWindow(
    const SubmapGrid & grid,
    const std::vector<ContinuousTimeWindowScan> & window_scans,
    double gyro_bias,
    const std::vector<ImuGyroSample> & imu_samples,
    const std::vector<ContinuousTimeOdomSample> & odom_samples,
    double init_time_offset_s = 0.0) const;

  // 均匀三次 B 样条基函数及其关于时间的一阶导数（公开便于单元测试验证）
  static void evalCubicBasis(double u, double inv_dt, double B[4], double dB[4]);

private:
  ContinuousTimeConfig cfg_{};
};

}  // namespace sloc
