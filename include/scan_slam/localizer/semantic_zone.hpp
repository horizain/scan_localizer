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
// 地图语义区域旁路策略模块（零 ROS / 零第三方依赖，不侵入 LocalizerCore）
//
// - 支持 "策略模板 (profiles) + 区域实例 (zones)" 数据驱动扩展，向后兼容未知字段；
// - 支持两种空间语义：
//     1) robot_pose：车身进入多边形时按 priority 逐层叠加参数覆盖（含几何滞回）；
//     2) scan_mask ：仅在 TRACKING 稳态下剔除落入多边形内的激光端点（玻璃/变动货架），
//                    带保底点数下限防止饿死匹配器；
// - 支持 map_hash + 栅格元数据两级校验（精确匹配 / 元数据兼容告警 / 跨图强拒载）；
// - 热路径采用 256 位定长位图 ZoneMask，稳态零堆分配。
// ============================================================================
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "scan_slam/common/map_field.hpp"
#include "scan_slam/common/scan_filter.hpp"
#include "scan_slam/common/se2.hpp"
#include "scan_slam/localizer/localizer_core.hpp"

namespace sloc
{

inline constexpr std::size_t kMaxSemanticZones = 256u;

struct ZoneMask
{
  std::array<std::uint64_t, 4> bits{0u, 0u, 0u, 0u};

  void clear() {bits = {0u, 0u, 0u, 0u};}
  bool any() const
  {
    return (bits[0] | bits[1] | bits[2] | bits[3]) != 0u;
  }
  bool test(std::size_t idx) const
  {
    if (idx >= kMaxSemanticZones) {return false;}
    return ((bits[idx >> 6u] >> (idx & 63u)) & 1ULL) != 0u;
  }
  void set(std::size_t idx)
  {
    if (idx >= kMaxSemanticZones) {return;}
    bits[idx >> 6u] |= (std::uint64_t{1} << (idx & 63u));
  }
  bool operator==(const ZoneMask & o) const {return bits == o.bits;}
  bool operator!=(const ZoneMask & o) const {return bits != o.bits;}
};

enum class ZoneScope : std::uint8_t
{
  kRobotPose = 0,
  kScanMask = 1,
};

enum class ZoneHashMatch : std::uint8_t
{
  kUnchecked = 0,
  kExactHash = 1,
  kMetaOnly = 2,
  kMismatch = 3,
};

struct ZoneMapMeta
{
  bool valid{false};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
};

// 无状态、热切换绝对安全的区域参数覆盖白名单（禁止修改 anomaly_window 等历史队列长度）
struct ZonePolicyOverride
{
  std::optional<double> min_score;
  std::optional<double> min_inlier_ratio;
  std::optional<double> mahal_gate;
  std::optional<double> max_cov_eig;
  std::optional<double> global_jump_score_margin;
  std::optional<int> hyp_ambiguous_confirm_frames;
  std::optional<double> odom_trans_var_per_m;
  std::optional<double> odom_rot_var_per_rad;
  std::optional<double> scan_range_max;
  std::optional<double> scan_outlier_radius;
  std::optional<double> scan_jump_edge_m;
  std::optional<double> scan_max_grazing_deg;
  std::optional<int> scan_stack_frames;
  std::optional<bool> disable_wall_phys;

  void merge_from(const ZonePolicyOverride & other);
};

struct SemanticZone
{
  std::string id;
  std::string name;
  std::string profile;
  ZoneScope scope{ZoneScope::kRobotPose};
  int priority{0};
  double hysteresis_m{0.15};
  std::vector<Vec2> polygon;
  double min_x{0.0};
  double max_x{0.0};
  double min_y{0.0};
  double max_y{0.0};
  ZonePolicyOverride policy;
};

// 2D 射线法点在多边形内判定与点到多边形边界最小欧氏距离
bool point_in_polygon(const Vec2 & p, const std::vector<Vec2> & poly);
double point_to_polygon_edge_dist(const Vec2 & p, const std::vector<Vec2> & poly);

class SemanticZoneMap {
public:
  bool empty() const {return zones_.empty();}
  std::size_t size() const {return zones_.size();}
  const std::vector<SemanticZone> & zones() const {return zones_;}
  const std::string & map_hash() const {return map_hash_;}
  const ZoneMapMeta & map_meta() const {return map_meta_;}
  bool has_scan_mask_zones() const {return has_scan_mask_;}

  // 与目标地图进行两级校验（先比元数据坐标系，再比内容哈希）
  ZoneHashMatch validate_against(
    const MapField & field, bool strict_hash = false) const;

  // 零堆分配评估当前位姿命中的 robot_pose 区域位图（进区严格在内，出区需超 hysteresis_m）
  ZoneMask evaluate_robot_zones(
    const Pose2 & pose, const ZoneMask & prev_mask) const;

  // 纯函数叠加工况策略到 core_cfg / filter_cfg（遵守状态机安全回退与自动 GLOBAL 保护）
  void apply_policy(
    const ZoneMask & mask,
    LocState state,
    bool manual_global,
    double pos_sigma_m,
    CoreConfig & core_cfg,
    ScanFilterConfig & filter_cfg) const;

  // 仅在 TRACKING 稳态且位姿标准差 < 0.25m 时剔除落入 scan_mask 多边形内的激光端点
  Scan apply_scan_mask(
    const Scan & in,
    const Pose2 & pose_pred,
    LocState state,
    double pos_sigma_m,
    std::size_t min_surviving_points = 20u,
    double min_surviving_ratio = 0.15) const;

  // 格式化当前活跃区域名称列表（逗号分隔；仅在掩码变化或诊断上报时调用）
  std::string format_active_names(const ZoneMask & mask) const;

  // 内置通用场景默认策略模板（corridor / precision_dock / high_dynamic / glass）
  static ZonePolicyOverride builtin_profile(const std::string & name);

  void clear();
  void set_metadata(std::string hash, ZoneMapMeta meta);
  bool add_zone(SemanticZone z);
  void finalize();

private:
  std::string map_hash_;
  ZoneMapMeta map_meta_;
  std::vector<SemanticZone> zones_;
  bool has_scan_mask_{false};
};

// 从 JSON 文本或文件加载语义区域地图（内置零依赖解析器，严格校验边界与有限数）
bool load_semantic_zones_json(
  const std::string & json_text,
  SemanticZoneMap & out,
  std::string * err_out = nullptr);

bool load_semantic_zones_file(
  const std::string & path,
  SemanticZoneMap & out,
  std::string * err_out = nullptr);

}  // namespace sloc
