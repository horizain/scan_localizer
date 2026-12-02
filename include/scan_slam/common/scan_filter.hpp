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
// 可插拔激光前处理过滤链（零 ROS 依赖，位于 LocalizerCore 之前）
//
// - 车体自遮挡裁剪：支持近距半径裁剪与矩形 footprint 裁剪（剔除货叉/支架回波）；
// - 孤立飞点滤波：按有序激光邻域窗口剔除玻璃/灰尘单点飞点，O(N) 零额外堆分配。
// ============================================================================
#include "scan_slam/common/se2.hpp"

namespace sloc
{

struct ScanFilterConfig
{
  // 近距圆形自遮挡裁剪半径 (m)，<=0 关闭
  double self_crop_radius{0.0};

  // 远距截断上限 (m)，<=0 关闭（如对接区忽略远处通道杂波）
  double range_max{0.0};

  // 可选车体矩形自遮挡裁剪盒（base_link 系），enable_box_crop=true 时生效
  bool enable_box_crop{false};
  double crop_min_x{-0.30};
  double crop_max_x{0.30};
  double crop_min_y{-0.25};
  double crop_max_y{0.25};

  // 孤立飞点滤波半径 (m)，<=0 关闭；在前后 ±neighbor_window 束内至少需 min_neighbors 个近邻
  double outlier_radius{0.0};
  int outlier_min_neighbors{1};
  int outlier_window{4};

  // 金属边缘混合像素跳变飞点滤波 (m)，<=0 关闭；拦截前景-背景深度阶跃间的孤立拖尾点
  double jump_edge_thresh_m{0.0};

  // 大入射角掠射墙面剔除阈值 (deg，如 78.0)，<=0 关闭；消除斜射光斑拉长带来的系统偏置
  double max_grazing_angle_deg{0.0};

  bool active() const
  {
    return self_crop_radius > 0.0 || range_max > 0.0 ||
           enable_box_crop || outlier_radius > 0.0 ||
           jump_edge_thresh_m > 0.0 || max_grazing_angle_deg > 0.0;
  }
};

// 执行前处理过滤（均关闭时直接返回拷贝；保留原始激光顺序）
Scan filter_scan(const Scan & in, const ScanFilterConfig & cfg);

// 基于 6-DoF IMU 横滚/俯仰角将 2D 激光平面点云水平投影至重力对齐平面（z=0）
Scan project_scan_horizontal(const Scan & in, double roll_rad, double pitch_rad);

}  // namespace sloc
