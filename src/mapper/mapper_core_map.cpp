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

#include "scan_slam/mapper/mapper_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "scan_slam/common/thread_utils.hpp"

namespace sloc
{

GlobalMapSnapshot MapperCore::captureGlobalMapSnapshot() const
{
  GlobalMapSnapshot snap;
  snap.version = map_version_;
  snap.resolution = std::max(1e-3, cfg_.submap.resolution);
  snap.occ_thresh = cfg_.submap.occ_thresh;
  snap.free_thresh = cfg_.submap.free_thresh;
  if (keyframes_.empty() && finished_submaps_.empty()) {
    return snap;
  }

  snap.slices.reserve(finished_submaps_.size() + active_submaps_.size());
  for (const auto & sm : finished_submaps_) {
    if (!sm.grid || sm.grid->empty()) {
      continue;
    }
    GlobalMapSubmapSlice sl;
    sl.immutable_grid = sm.grid;
    sl.width = sm.grid->width();
    sl.height = sm.grid->height();
    sl.origin_x = sm.grid->originX();
    sl.origin_y = sm.grid->originY();
    sl.resolution = sm.grid->resolution();
    const Pose2 anchor_now = graph_.nodePose(sm.anchor_kf_id);
    sl.sm_to_world = anchor_now * sm.anchor_pose_at_creation.inverse();
    snap.slices.push_back(std::move(sl));
  }
  for (const auto & sm : active_submaps_) {
    if (!sm.grid || sm.grid->empty()) {
      continue;
    }
    GlobalMapSubmapSlice sl;
    sl.copied_prob_u8 = sm.grid->quantizedProbData();
    sl.width = sm.grid->width();
    sl.height = sm.grid->height();
    sl.origin_x = sm.grid->originX();
    sl.origin_y = sm.grid->originY();
    sl.resolution = sm.grid->resolution();
    const Pose2 anchor_now = graph_.nodePose(sm.anchor_kf_id);
    sl.sm_to_world = anchor_now * sm.anchor_pose_at_creation.inverse();
    snap.slices.push_back(std::move(sl));
  }
  return snap;
}

OccupancyGrid MapperCore::buildGlobalMapFromSnapshot(const GlobalMapSnapshot & snap)
{
  const ScopedThreadName scoped_name("smap_mapbuild");
  if (snap.slices.empty()) {
    return OccupancyGrid{};
  }

  struct StitchedSubmap
  {
    const std::uint8_t * p8{nullptr};
    int sw{0};
    int sh{0};
    double s_ox{0.0};
    double s_oy{0.0};
    double s_inv_res{1.0};
    Pose2 w2sm{};
    double min_wx{0.0}, min_wy{0.0}, max_wx{0.0}, max_wy{0.0};
  };
  std::vector<StitchedSubmap> items;
  items.reserve(snap.slices.size());

  double g_min_x = std::numeric_limits<double>::infinity();
  double g_min_y = std::numeric_limits<double>::infinity();
  double g_max_x = -std::numeric_limits<double>::infinity();
  double g_max_y = -std::numeric_limits<double>::infinity();

  for (const auto & sl : snap.slices) {
    const std::uint8_t * p8 = sl.immutable_grid ?
      sl.immutable_grid->quantizedProbData().data() :
      sl.copied_prob_u8.data();
    const std::size_t expected =
      static_cast<std::size_t>(std::max(0, sl.width)) *
      static_cast<std::size_t>(std::max(0, sl.height));
    if (p8 == nullptr || expected == 0u) {
      continue;
    }
    const Pose2 & sm_to_w = sl.sm_to_world;
    const Pose2 w_to_sm = sm_to_w.inverse();
    const double sx0 = sl.origin_x;
    const double sy0 = sl.origin_y;
    const double sx1 = sx0 + static_cast<double>(sl.width) * sl.resolution;
    const double sy1 = sy0 + static_cast<double>(sl.height) * sl.resolution;
    const double c = std::cos(sm_to_w.theta);
    const double sn = std::sin(sm_to_w.theta);

    const double cx_arr[4] = {sx0, sx1, sx0, sx1};
    const double cy_arr[4] = {sy0, sy0, sy1, sy1};
    StitchedSubmap item;
    item.p8 = p8;
    item.sw = sl.width;
    item.sh = sl.height;
    item.s_ox = sl.origin_x;
    item.s_oy = sl.origin_y;
    item.s_inv_res = 1.0 / std::max(1e-3, sl.resolution);
    item.w2sm = w_to_sm;
    item.min_wx = std::numeric_limits<double>::infinity();
    item.min_wy = std::numeric_limits<double>::infinity();
    item.max_wx = -std::numeric_limits<double>::infinity();
    item.max_wy = -std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
      const double wx = sm_to_w.x + c * cx_arr[k] - sn * cy_arr[k];
      const double wy = sm_to_w.y + sn * cx_arr[k] + c * cy_arr[k];
      item.min_wx = std::min(item.min_wx, wx);
      item.min_wy = std::min(item.min_wy, wy);
      item.max_wx = std::max(item.max_wx, wx);
      item.max_wy = std::max(item.max_wy, wy);
    }
    g_min_x = std::min(g_min_x, item.min_wx);
    g_min_y = std::min(g_min_y, item.min_wy);
    g_max_x = std::max(g_max_x, item.max_wx);
    g_max_y = std::max(g_max_y, item.max_wy);
    items.push_back(item);
  }
  if (items.empty()) {
    return OccupancyGrid{};
  }

  const double res = std::max(1e-3, snap.resolution);
  const double inv_res = 1.0 / res;
  const int min_ix = static_cast<int>(std::floor(g_min_x * inv_res));
  const int min_iy = static_cast<int>(std::floor(g_min_y * inv_res));
  const int max_ix = static_cast<int>(std::ceil(g_max_x * inv_res));
  const int max_iy = static_cast<int>(std::ceil(g_max_y * inv_res));
  const int W = std::max(1, max_ix - min_ix + 1);
  const int H = std::max(1, max_iy - min_iy + 1);
  const double ox = static_cast<double>(min_ix) * res;
  const double oy = static_cast<double>(min_iy) * res;

  std::array<float, 256> u8_to_lo{};
  for (int v = 0; v <= 254; ++v) {
    const double p = std::clamp(static_cast<double>(v) / 254.0, 1e-4, 1.0 - 1e-4);
    u8_to_lo[static_cast<std::size_t>(v)] = static_cast<float>(std::log(p / (1.0 - p)));
  }
  u8_to_lo[255] = 0.0f;

  const std::size_t n_cells = static_cast<std::size_t>(W) * static_cast<std::size_t>(H);
  OccupancyGrid grid;
  grid.width = W;
  grid.height = H;
  grid.resolution = res;
  grid.origin_x = ox;
  grid.origin_y = oy;
  grid.cells.assign(n_cells, static_cast<std::int8_t>(-1));

  auto to_lo = [](double pr) {
      const double c = std::clamp(pr, 1e-4, 1.0 - 1e-4);
      return static_cast<float>(std::log(c / (1.0 - c)));
    };
  const float lo_occ = to_lo(snap.occ_thresh);
  const float lo_free = to_lo(snap.free_thresh);

  // 按行条带流式累加 Log-Odds，避免高分辨率大图一次性分配 W*H*(4+2) 字节瞬时内存峰值
  constexpr int kStripRows = 128;
  const int strip_h_max = std::min(H, kStripRows);
  const std::size_t strip_cap =
    static_cast<std::size_t>(W) * static_cast<std::size_t>(strip_h_max);
  std::vector<float> sum_lo(strip_cap, 0.0f);
  std::vector<float> sum_w(strip_cap, 0.0f);

  for (int strip_y0 = 0; strip_y0 < H; strip_y0 += kStripRows) {
    const int strip_y1 = std::min(H - 1, strip_y0 + kStripRows - 1);
    const std::size_t strip_cells =
      static_cast<std::size_t>(strip_y1 - strip_y0 + 1) * static_cast<std::size_t>(W);
    std::fill_n(sum_lo.begin(), strip_cells, 0.0f);
    std::fill_n(sum_w.begin(), strip_cells, 0.0f);

    for (const auto & it : items) {
      const int gy0 = std::max(strip_y0, static_cast<int>(std::floor((it.min_wy - oy) * inv_res)));
      const int gy1 = std::min(strip_y1, static_cast<int>(std::ceil((it.max_wy - oy) * inv_res)));
      if (gy0 > gy1) {
        continue;
      }
      const int gx0 = std::max(0, static_cast<int>(std::floor((it.min_wx - ox) * inv_res)));
      const int gx1 = std::min(W - 1, static_cast<int>(std::ceil((it.max_wx - ox) * inv_res)));

      const double c = std::cos(it.w2sm.theta);
      const double sn = std::sin(it.w2sm.theta);
      const double step_sx = c * res * it.s_inv_res;
      const double step_sy = sn * res * it.s_inv_res;

      for (int gy = gy0; gy <= gy1; ++gy) {
        const double wy = oy + (static_cast<double>(gy) + 0.5) * res;
        const double wx0 = ox + (static_cast<double>(gx0) + 0.5) * res;
        double sx_f = (it.w2sm.x + c * wx0 - sn * wy - it.s_ox) * it.s_inv_res;
        double sy_f = (it.w2sm.y + sn * wx0 + c * wy - it.s_oy) * it.s_inv_res;
        const std::size_t local_row =
          static_cast<std::size_t>(gy - strip_y0) * static_cast<std::size_t>(W);
        for (int gx = gx0; gx <= gx1; ++gx) {
          const int sx = static_cast<int>(std::floor(sx_f));
          const int sy = static_cast<int>(std::floor(sy_f));
          if (static_cast<unsigned>(sx) < static_cast<unsigned>(it.sw) &&
            static_cast<unsigned>(sy) < static_cast<unsigned>(it.sh))
          {
            const std::uint8_t v =
              it.p8[static_cast<std::size_t>(sy) * static_cast<std::size_t>(it.sw) + sx];
            if (v != 255u) {
              const std::size_t local_idx = local_row + static_cast<std::size_t>(gx);
              const float lo_v = u8_to_lo[v];
              // 适度提高已确认占据子图的融合权重，防止早期远距/漂移白区子图把后发现的墙体稀释为自由区
              const float w_v = (lo_v >= lo_occ) ? 1.5f : 1.0f;
              sum_lo[local_idx] += lo_v * w_v;
              sum_w[local_idx] += w_v;
            }
          }
          sx_f += step_sx;
          sy_f += step_sy;
        }
      }
    }

    const std::size_t global_offset =
      static_cast<std::size_t>(strip_y0) * static_cast<std::size_t>(W);
    for (std::size_t i = 0; i < strip_cells; ++i) {
      if (sum_w[i] <= 0.0f) {
        continue;
      }
      const float avg_lo = sum_lo[i] / sum_w[i];
      if (avg_lo >= lo_occ) {
        grid.cells[global_offset + i] = 100;
      } else if (avg_lo <= lo_free) {
        grid.cells[global_offset + i] = 0;
      }
    }
  }
  return grid;
}

OccupancyGrid MapperCore::buildGlobalMap(bool force_reproject) const
{
  const ScopedThreadName scoped_name("smap_mapbuild");
  if (keyframes_.empty() && finished_submaps_.empty()) {
    return OccupancyGrid{};
  }
  if (force_reproject) {
    SubmapConfig reproj_cfg = cfg_.submap;
    reproj_cfg.enable_dynamic_filter = false;
    reproj_cfg.dedup_log_odds_per_scan = true;
    reproj_cfg.use_tsdf_matching = false;
    if (reproj_cfg.max_free_ray_range <= 0.0 && cfg_.reproj_max_free_ray_range > 0.0) {
      reproj_cfg.max_free_ray_range = cfg_.reproj_max_free_ray_range;
    }
    if (cfg_.reproj_max_hit_range > 0.0) {
      reproj_cfg.max_ray_range = std::min(reproj_cfg.max_ray_range, cfg_.reproj_max_hit_range);
    }
    reproj_cfg.hit_prob = std::max(reproj_cfg.hit_prob, 0.68);
    reproj_cfg.miss_prob = std::max(reproj_cfg.miss_prob, 0.42);
    reproj_cfg.occ_thresh = std::max(reproj_cfg.occ_thresh, 0.60);
    if (keyframes_.size() >= 10u && cfg_.reproj_min_occ_hits > 1) {
      reproj_cfg.min_occ_hits = std::max(reproj_cfg.min_occ_hits, cfg_.reproj_min_occ_hits);
    }
    ScanFilterConfig reproj_filter;
    reproj_filter.max_grazing_angle_deg = cfg_.reproj_grazing_angle_deg;
    const bool use_grazing = (cfg_.reproj_grazing_angle_deg > 10.0 &&
      cfg_.reproj_grazing_angle_deg < 89.5);
    SubmapGrid global_grid(-1, Pose2{}, reproj_cfg);
    for (const auto & kf : keyframes_) {
      const Scan kf_scan = kf.scan.toScan();
      const Scan filtered = (use_grazing && kf_scan.points.size() >= 32u) ?
        filter_scan(kf_scan, reproj_filter) : kf_scan;
      global_grid.insertScan(graph_.nodePose(kf.id), filtered);
    }
    return global_grid.toOccupancyGrid();
  }
  return buildGlobalMapFromSnapshot(captureGlobalMapSnapshot());
}

double MapperCore::alignToDominantWallAxis()
{
  if (keyframes_.empty() || graph_.numNodes() == 0u) {
    return 0.0;
  }
  constexpr int kBins = 180;
  constexpr double kHalfPi = 0.5 * kPi;
  constexpr double kQuarterPi = 0.25 * kPi;
  std::array<double, kBins> hist{};
  hist.fill(0.0);
  int total_chords = 0;
  const std::size_t kf_step = std::max<std::size_t>(1u, keyframes_.size() / 200u);
  for (std::size_t ki = 0; ki < keyframes_.size(); ki += kf_step) {
    const auto & kf = keyframes_[ki];
    const Scan kf_scan = kf.scan.toScan();
    const std::size_t n = kf_scan.points.size();
    if (n < 16u) {
      continue;
    }
    const Pose2 p = graph_.nodePose(kf.id);
    const double c = std::cos(p.theta);
    const double s = std::sin(p.theta);
    const std::size_t stride = std::max<std::size_t>(1u, n / 180u);
    for (std::size_t i = 0; i + stride < n; i += stride) {
      const Vec2 & a = kf_scan.points[i];
      const Vec2 & b = kf_scan.points[i + stride];
      const double dxb = b.x() - a.x();
      const double dyb = b.y() - a.y();
      const double len = std::hypot(dxb, dyb);
      if (len < 0.10 || len > 0.80) {
        continue;
      }
      const double wx = c * dxb - s * dyb;
      const double wy = s * dxb + c * dyb;
      double ang = std::atan2(wy, wx);
      ang = std::fmod(ang + 2.0 * kPi, kHalfPi);
      if (ang >= kQuarterPi) {
        ang -= kHalfPi;
      }
      int bin = static_cast<int>(std::floor((ang + kQuarterPi) / kHalfPi * kBins));
      bin = std::clamp(bin, 0, kBins - 1);
      hist[static_cast<std::size_t>(bin)] += len;
      ++total_chords;
    }
  }
  if (total_chords < 64) {
    return 0.0;
  }
  std::array<double, kBins> smooth{};
  double sum = 0.0;
  int best_bin = 0;
  double best_val = -1.0;
  for (int i = 0; i < kBins; ++i) {
    const auto at = [&](int idx) {
        return hist[static_cast<std::size_t>((idx + kBins) % kBins)];
      };
    const double v = (at(i - 2) + 4.0 * at(i - 1) + 6.0 * at(i) +
      4.0 * at(i + 1) + at(i + 2)) / 16.0;
    smooth[static_cast<std::size_t>(i)] = v;
    sum += v;
    if (v > best_val) {
      best_val = v;
      best_bin = i;
    }
  }
  const double mean_val = sum / static_cast<double>(kBins);
  if (mean_val <= 1e-9 || (best_val / mean_val) < 2.0) {
    return 0.0;
  }
  const double y0 = smooth[static_cast<std::size_t>((best_bin - 1 + kBins) % kBins)];
  const double y1 = smooth[static_cast<std::size_t>(best_bin)];
  const double y2 = smooth[static_cast<std::size_t>((best_bin + 1) % kBins)];
  const double denom = (y0 - 2.0 * y1 + y2);
  const double delta = (std::abs(denom) > 1e-9) ?
    std::clamp(0.5 * (y0 - y2) / denom, -0.5, 0.5) : 0.0;
  const double dom_ang = ((static_cast<double>(best_bin) + 0.5 + delta) /
    static_cast<double>(kBins)) * kHalfPi - kQuarterPi;
  const double rot_rad = -dom_ang;
  if (std::abs(rot_rad) < 0.0035) {
    return 0.0;
  }
  const Pose2 rot(0.0, 0.0, rot_rad);
  for (std::size_t i = 0; i < graph_.numNodes(); ++i) {
    const int nid = static_cast<int>(i);
    graph_.setNodePose(nid, rot * graph_.nodePose(nid));
  }
  current_pose_ = rot * current_pose_;
  last_kf_pose_ = rot * last_kf_pose_;
  ++map_version_;
  return rot_rad;
}

bool MapperCore::saveMapYaml(
  const std::string & base_path, std::string & err, bool force_auto_align)
{
  optimizeGraph();
  if (cfg_.enable_map_auto_align || force_auto_align) {
    (void)alignToDominantWallAxis();
  }
  const OccupancyGrid grid = buildGlobalMap(cfg_.final_map_reproject);
  if (grid.width <= 0 || grid.height <= 0) {
    err = "MapperCore::saveMapYaml: empty global map";
    return false;
  }
  return save_map_yaml(grid, base_path, err);
}


OccupancyGrid MapperCore::buildRoiPatchMap(
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, double margin_m) const
{
  const ScopedThreadName scoped_name("smap_patch");
  if (keyframes_.empty() || !std::isfinite(min_x) || !std::isfinite(max_x) ||
    !std::isfinite(min_y) || !std::isfinite(max_y) ||
    max_x <= min_x || max_y <= min_y)
  {
    return OccupancyGrid{};
  }
  const double res = std::clamp(resolution_m, 0.01, 0.10);
  const double margin = std::max(0.0, margin_m);
  const double roi_x0 = min_x - margin;
  const double roi_x1 = max_x + margin;
  const double roi_y0 = min_y - margin;
  const double roi_y1 = max_y + margin;

  SubmapConfig pcfg = cfg_.submap;
  pcfg.resolution = res;
  pcfg.use_tsdf_matching = false;
  pcfg.use_intensity_layer = false;
  const double reach = std::max(2.0, std::min(pcfg.max_ray_range, 16.0));
  SubmapGrid fine_sm(-2, Pose2{}, pcfg);
  int inserted = 0;
  for (const auto & kf : keyframes_) {
    const Pose2 p = graph_.nodePose(kf.id);
    if (p.x < roi_x0 - reach || p.x > roi_x1 + reach ||
      p.y < roi_y0 - reach || p.y > roi_y1 + reach)
    {
      continue;
    }
    fine_sm.insertScan(p, kf.scan.toScan());
    ++inserted;
  }
  if (inserted == 0 || fine_sm.empty()) {
    return OccupancyGrid{};
  }

  const OccupancyGrid full = fine_sm.toOccupancyGrid();
  if (full.width <= 0 || full.height <= 0) {
    return OccupancyGrid{};
  }
  const int ix0 = std::clamp(
    static_cast<int>(std::floor((roi_x0 - full.origin_x) / full.resolution)), 0, full.width - 1);
  const int ix1 = std::clamp(
    static_cast<int>(std::ceil((roi_x1 - full.origin_x) / full.resolution)), ix0 + 1, full.width);
  const int iy0 = std::clamp(
    static_cast<int>(std::floor((roi_y0 - full.origin_y) / full.resolution)), 0, full.height - 1);
  const int iy1 = std::clamp(
    static_cast<int>(std::ceil((roi_y1 - full.origin_y) / full.resolution)), iy0 + 1, full.height);

  OccupancyGrid patch;
  patch.resolution = full.resolution;
  patch.width = ix1 - ix0;
  patch.height = iy1 - iy0;
  patch.origin_x = full.origin_x + static_cast<double>(ix0) * full.resolution;
  patch.origin_y = full.origin_y + static_cast<double>(iy0) * full.resolution;
  patch.cells.assign(
    static_cast<std::size_t>(patch.width) * static_cast<std::size_t>(patch.height), -1);
  for (int y = 0; y < patch.height; ++y) {
    const int sy = iy0 + y;
    for (int x = 0; x < patch.width; ++x) {
      const int sx = ix0 + x;
      patch.cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(patch.width) +
        static_cast<std::size_t>(x)] =
        full.cells[static_cast<std::size_t>(sy) * static_cast<std::size_t>(full.width) +
        static_cast<std::size_t>(sx)];
    }
  }
  return patch;
}

bool MapperCore::saveRoiPatchMapYaml(
  const std::string & base_path,
  double min_x, double max_x, double min_y, double max_y,
  double resolution_m, std::string & err, double margin_m)
{
  optimizeGraph();
  const OccupancyGrid patch = buildRoiPatchMap(
    min_x, max_x, min_y, max_y, resolution_m, margin_m);
  if (patch.width <= 0 || patch.height <= 0) {
    err = "MapperCore::saveRoiPatchMapYaml: empty ROI patch map";
    return false;
  }
  return save_map_yaml(patch, base_path, err);
}

}  // namespace sloc
