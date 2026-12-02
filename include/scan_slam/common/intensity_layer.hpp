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

#pragma once
// ============================================================================
// IntensityLayer2D —— 轻量 2D 反射强度栅格层与退化走廊 1D 切向修正（零 ROS 依赖）
//
// 供 SubmapGrid（建图前端）与 LocalizerCore（已知地图导航定位）共享：
//   · 按需分配，与占据栅格同坐标系，支持动态扩容与视角多样化 8-bit 掩码防静止过自信；
//   · 三道硬锁 1D 有界切向位移搜索：
//       1) 调用方仅在几何退化（λ_min / λ_max < 0.08）时沿弱平移切向触发；
//       2) 局部去均值归一化（NCC）抗跨天增益漂移 + 均匀墙对比度门控 + 多峰边距弃权；
//       3) 双侧墙一致性校验（左右墙各自最优位移偏差超限则弃权）；
//   · 支持独立可选伴随文件（.intensity.bin）持久化，不破坏现有 .pgm/.yaml/.ssmap 兼容。
// ============================================================================
#include <cstdint>
#include <string>
#include <vector>

#include "Eigen/Core"

#include "scan_slam/common/se2.hpp"

namespace sloc
{

enum class IntensityRefineReason : std::uint8_t
{
  kAccepted = 0,
  kInsufficientPoints = 1,
  kUniformWall = 2,
  kLowScore = 3,
  kMultipeakAmbiguous = 4,
  kWallDisagree = 5,
};

struct IntensityFrontendConfig
{
  double search_radius_m{0.35};       // 围绕几何解的 1D 切向搜索半径 (m)
  double step_m{0.025};               // 1D 切向粗搜步长 (m)
  int min_points{12};                 // 参与切向匹配的最少有效强度点数
  double min_contrast{2.0};           // 查询强度标准差下限（拦截均匀白墙）
  double min_ncc{0.45};               // 归一化互相关得分下限
  double peak_exclusion_m{0.15};      // 次峰搜索排除主峰邻域半径 (m)
  double min_peak_margin{0.08};       // 主峰相对次峰最小边距（拦截重复门框）
  double max_wall_disagree_m{0.08};   // 左右双侧墙各自最优位移最大容许偏差 (m)
  double base_sigma_m{0.03};          // 切向修正基准标准差 (m)
};

struct IntensityRefineResult
{
  bool accepted{false};
  double delta_s_m{0.0};              // 沿 tangent_dir 的切向修正位移 (m)
  double ncc_score{0.0};
  double peak_margin{0.0};
  double sigma_s_m{0.05};
  int used_points{0};
  IntensityRefineReason reason{IntensityRefineReason::kInsufficientPoints};
};

class IntensityLayer2D
{
public:
  IntensityLayer2D() = default;

  bool empty() const {return width_ <= 0 || height_ <= 0 || obs_count_.empty();}
  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}

  // 与占据子图同步扩容（保留已有栅格统计量）
  void ensureGrid(int width, int height, double origin_x, double origin_y, double resolution);

  // 将一帧带强度的扫描写入 2D 强度层（带 8-bit 视角/位置多样性门控防原地堆满置信度）
  void insertScan(const Pose2 & pose_in_map, const Scan & scan);

  // 查询世界坐标 (wx, wy) 处的双线性插值强度与置信度权重（无有效观测返回 false）
  bool sampleWorld(double wx, double wy, double & mean_out, double & weight_out) const;

  // 查询整数格统计量（供后台纹理转折点索引使用）
  bool cellStats(int ix, int iy, double & mean_out, double & std_out, int & obs_out) const;

  // 在几何退化弱平移方向 tangent_dir（单位向量）上执行三道硬锁 1D 有界切向精修
  IntensityRefineResult refineAlongDirection(
    const Pose2 & pose_in_map,
    const Scan & scan,
    const Eigen::Vector2d & tangent_dir,
    const IntensityFrontendConfig & cfg = {}) const;

  // 伴随二进制文件读写（magic "SLOI", v1，不破坏 .pgm/.yaml/.ssmap 兼容）
  bool saveToFile(
    const std::string & path,
    std::uint64_t map_hash,
    const std::string & calib_tag,
    std::string & err) const;

  bool loadFromFile(
    const std::string & path,
    std::uint64_t expected_map_hash,
    const std::string & expected_calib_tag,
    std::string & err);

  void clear();

private:
  int width_{0};
  int height_{0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double resolution_{0.05};

  std::vector<float> mean_;
  std::vector<float> m2_;
  std::vector<std::uint8_t> obs_count_;
  std::vector<std::uint8_t> view_mask_;
};

}  // namespace sloc
