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

#include "scan_slam/common/scan_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace sloc
{

Scan filter_scan(const Scan & in, const ScanFilterConfig & cfg)
{
  if (!cfg.active() || in.points.empty()) {
    return in;
  }

  const bool use_rad_crop = std::isfinite(cfg.self_crop_radius) && cfg.self_crop_radius > 0.0;
  const double crop_r2 = use_rad_crop ? (cfg.self_crop_radius * cfg.self_crop_radius) : 0.0;
  const bool use_range_max = std::isfinite(cfg.range_max) && cfg.range_max > 0.0;
  const double max_r2 = use_range_max ? (cfg.range_max * cfg.range_max) : 0.0;
  const bool use_box_crop = cfg.enable_box_crop &&
    std::isfinite(cfg.crop_min_x) && std::isfinite(cfg.crop_max_x) &&
    std::isfinite(cfg.crop_min_y) && std::isfinite(cfg.crop_max_y) &&
    cfg.crop_min_x <= cfg.crop_max_x && cfg.crop_min_y <= cfg.crop_max_y;

  const bool has_origins = (in.origins.size() == in.points.size());
  const bool has_intens = (in.intensities.size() == in.points.size());
  const bool has_sids = (in.sensor_ids.size() == in.points.size());

  // 1) 车体自遮挡裁剪（圆形 + 可选矩形 footprint）
  std::vector<Vec2> stage1;
  std::vector<Vec2> stage1_orig;
  std::vector<float> stage1_int;
  std::vector<std::uint8_t> stage1_sid;
  stage1.reserve(in.points.size());
  if (has_origins) {stage1_orig.reserve(in.origins.size());}
  if (has_intens) {stage1_int.reserve(in.intensities.size());}
  if (has_sids) {stage1_sid.reserve(in.sensor_ids.size());}
  for (std::size_t i = 0; i < in.points.size(); ++i) {
    const auto & pt = in.points[i];
    if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) {continue;}
    const double r2 = pt.squaredNorm();
    if (use_rad_crop && r2 < crop_r2) {continue;}
    if (use_range_max && r2 > max_r2) {continue;}
    if (use_box_crop &&
      pt.x() >= cfg.crop_min_x && pt.x() <= cfg.crop_max_x &&
      pt.y() >= cfg.crop_min_y && pt.y() <= cfg.crop_max_y)
    {
      continue;
    }
    stage1.push_back(pt);
    if (has_origins) {stage1_orig.push_back(in.origins[i]);}
    if (has_intens) {stage1_int.push_back(in.intensities[i]);}
    if (has_sids) {stage1_sid.push_back(in.sensor_ids[i]);}
  }

  const bool use_outlier = std::isfinite(cfg.outlier_radius) && cfg.outlier_radius > 0.0 &&
    cfg.outlier_min_neighbors > 0;
  if (!use_outlier || stage1.size() <= 2u) {
    Scan out;
    out.points = std::move(stage1);
    if (has_origins) {out.origins = std::move(stage1_orig);}
    if (has_intens) {out.intensities = std::move(stage1_int);}
    if (has_sids) {out.sensor_ids = std::move(stage1_sid);}
    return out;
  }

  // 2) 有序激光邻域孤立飞点滤波（O(N * window)）
  const double out_r2 = cfg.outlier_radius * cfg.outlier_radius;
  const int win = std::clamp(cfg.outlier_window, 1, 16);
  const int min_nb = cfg.outlier_min_neighbors;
  const int n = static_cast<int>(stage1.size());

  Scan out;
  out.points.reserve(stage1.size());
  if (has_origins) {out.origins.reserve(stage1_orig.size());}
  if (has_intens) {out.intensities.reserve(stage1_int.size());}
  if (has_sids) {out.sensor_ids.reserve(stage1_sid.size());}
  for (int i = 0; i < n; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    const Vec2 & p = stage1[ui];
    int nb = 0;
    const int lo = std::max(0, i - win);
    const int hi = std::min(n - 1, i + win);
    for (int j = lo; j <= hi; ++j) {
      if (j == i) {continue;}
      if ((stage1[static_cast<std::size_t>(j)] - p).squaredNorm() <= out_r2) {
        ++nb;
        if (nb >= min_nb) {break;}
      }
    }
    if (nb >= min_nb) {
      out.points.push_back(p);
      if (has_origins) {out.origins.push_back(stage1_orig[ui]);}
      if (has_intens) {out.intensities.push_back(stage1_int[ui]);}
      if (has_sids) {out.sensor_ids.push_back(stage1_sid[ui]);}
    }
  }
  return out;
}


Scan project_scan_horizontal(const Scan & in, double roll_rad, double pitch_rad)
{
  if (in.points.empty() || !std::isfinite(roll_rad) || !std::isfinite(pitch_rad)) {
    return in;
  }
  if (std::abs(roll_rad) < 1e-4 && std::abs(pitch_rad) < 1e-4) {
    return in;
  }
  const double cr = std::cos(roll_rad);
  const double sr = std::sin(roll_rad);
  const double cp = std::cos(pitch_rad);
  const double sp = std::sin(pitch_rad);
  // R = R_y(pitch) * R_x(roll)，对 z=0 的点 (x, y, 0) 投影取水平分量 (x', y')
  const double r00 = cp;
  const double r01 = sp * sr;
  const double r10 = 0.0;
  const double r11 = cr;

  Scan out;
  out.points.reserve(in.points.size());
  for (const auto & p : in.points) {
    out.points.emplace_back(r00 * p.x() + r01 * p.y(), r10 * p.x() + r11 * p.y());
  }
  if (in.origins.size() == in.points.size()) {
    out.origins.reserve(in.origins.size());
    for (const auto & o : in.origins) {
      out.origins.emplace_back(r00 * o.x() + r01 * o.y(), r10 * o.x() + r11 * o.y());
    }
  }
  if (in.intensities.size() == in.points.size()) {
    out.intensities = in.intensities;
  }
  if (in.sensor_ids.size() == in.points.size()) {
    out.sensor_ids = in.sensor_ids;
  }
  return out;
}

}  // namespace sloc
