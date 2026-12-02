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

#include "scan_slam/common/intensity_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <utility>

namespace sloc
{

namespace
{

constexpr char kMagic[4] = {'S', 'L', 'O', 'I'};
constexpr std::uint32_t kFormatVersion = 1u;

struct EvalSample
{
  double wx;
  double wy;
  double intensity;
  double lateral_d;
};

struct PeakSearchOut
{
  bool valid{false};
  double best_delta{0.0};
  double best_ncc{0.0};
  double peak_margin{0.0};
  int used_points{0};
  IntensityRefineReason reason{IntensityRefineReason::kInsufficientPoints};
};

PeakSearchOut run1dSearch(
  const IntensityLayer2D & layer,
  const std::vector<EvalSample> & samples,
  const Eigen::Vector2d & tdir,
  const IntensityFrontendConfig & cfg,
  int min_pts)
{
  PeakSearchOut out;
  if (static_cast<int>(samples.size()) < min_pts) {
    out.reason = IntensityRefineReason::kInsufficientPoints;
    return out;
  }

  // 检查查询段本身对比度（过滤均匀墙面）
  double q_mean = 0.0;
  for (const auto & s : samples) {
    q_mean += s.intensity;
  }
  q_mean /= static_cast<double>(samples.size());
  double q_var = 0.0;
  for (const auto & s : samples) {
    const double d = s.intensity - q_mean;
    q_var += d * d;
  }
  q_var /= static_cast<double>(samples.size());
  if (std::sqrt(q_var) < cfg.min_contrast) {
    out.reason = IntensityRefineReason::kUniformWall;
    return out;
  }

  const double step = std::max(0.005, cfg.step_m);
  const int n_steps = std::max(1, static_cast<int>(std::lround(cfg.search_radius_m / step)));
  std::vector<std::pair<double, double>> scores;
  scores.reserve(static_cast<std::size_t>(2 * n_steps + 1));
  std::vector<int> counts;
  counts.reserve(static_cast<std::size_t>(2 * n_steps + 1));

  std::vector<double> m_vals;
  std::vector<double> q_vals;
  std::vector<double> w_vals;
  m_vals.reserve(samples.size());
  q_vals.reserve(samples.size());
  w_vals.reserve(samples.size());

  for (int k = -n_steps; k <= n_steps; ++k) {
    const double delta = static_cast<double>(k) * step;
    const double dx = delta * tdir.x();
    const double dy = delta * tdir.y();

    m_vals.clear();
    q_vals.clear();
    w_vals.clear();
    double w_sum = 0.0;
    double wm_sum = 0.0;
    double wq_sum = 0.0;

    for (const auto & s : samples) {
      double mv = 0.0;
      double mw = 0.0;
      if (!layer.sampleWorld(s.wx + dx, s.wy + dy, mv, mw)) {
        continue;
      }
      m_vals.push_back(mv);
      q_vals.push_back(s.intensity);
      w_vals.push_back(mw);
      w_sum += mw;
      wm_sum += mw * mv;
      wq_sum += mw * s.intensity;
    }

    if (static_cast<int>(m_vals.size()) < min_pts || w_sum < 1e-6) {
      scores.emplace_back(delta, -2.0);
      counts.push_back(static_cast<int>(m_vals.size()));
      continue;
    }

    const double mean_m = wm_sum / w_sum;
    const double mean_q = wq_sum / w_sum;
    double num = 0.0;
    double dm = 0.0;
    double dq = 0.0;
    for (std::size_t i = 0; i < m_vals.size(); ++i) {
      const double w = w_vals[i];
      const double am = m_vals[i] - mean_m;
      const double aq = q_vals[i] - mean_q;
      num += w * am * aq;
      dm += w * am * am;
      dq += w * aq * aq;
    }
    const double denom = std::sqrt(dm * dq);
    const double ncc = (denom > 1e-6 && std::sqrt(dm / w_sum) >= 0.5 * cfg.min_contrast) ?
      (num / denom) : -2.0;
    scores.emplace_back(delta, ncc);
    counts.push_back(static_cast<int>(m_vals.size()));
  }

  int best_i = -1;
  double best_sc = -1e9;
  for (int i = 0; i < static_cast<int>(scores.size()); ++i) {
    if (scores[static_cast<std::size_t>(i)].second > best_sc) {
      best_sc = scores[static_cast<std::size_t>(i)].second;
      best_i = i;
    }
  }
  if (best_i < 0 || best_sc < cfg.min_ncc) {
    out.reason = IntensityRefineReason::kLowScore;
    return out;
  }

  const double best_delta = scores[static_cast<std::size_t>(best_i)].first;
  double second_sc = -1e9;
  for (int i = 0; i < static_cast<int>(scores.size()); ++i) {
    const double d = scores[static_cast<std::size_t>(i)].first;
    const double sc = scores[static_cast<std::size_t>(i)].second;
    if (std::abs(d - best_delta) > cfg.peak_exclusion_m && sc > second_sc) {
      second_sc = sc;
    }
  }
  const double margin = (second_sc > -1.5) ? (best_sc - second_sc) : best_sc;
  if (second_sc > -1.5 && margin < cfg.min_peak_margin) {
    out.best_ncc = best_sc;
    out.peak_margin = margin;
    out.reason = IntensityRefineReason::kMultipeakAmbiguous;
    return out;
  }

  // 三点抛物线亚步长精修
  double refined_delta = best_delta;
  if (best_i > 0 && best_i + 1 < static_cast<int>(scores.size())) {
    const double yl = scores[static_cast<std::size_t>(best_i - 1)].second;
    const double yc = scores[static_cast<std::size_t>(best_i)].second;
    const double yr = scores[static_cast<std::size_t>(best_i + 1)].second;
    if (yl > -1.5 && yr > -1.5) {
      const double denom = yl - 2.0 * yc + yr;
      if (std::abs(denom) > 1e-9) {
        const double off = std::clamp(0.5 * (yl - yr) / denom, -0.5, 0.5);
        refined_delta += off * step;
      }
    }
  }

  out.valid = true;
  out.best_delta = refined_delta;
  out.best_ncc = best_sc;
  out.peak_margin = margin;
  out.used_points = counts[static_cast<std::size_t>(best_i)];
  out.reason = IntensityRefineReason::kAccepted;
  return out;
}

}  // namespace

void IntensityLayer2D::clear()
{
  width_ = 0;
  height_ = 0;
  origin_x_ = 0.0;
  origin_y_ = 0.0;
  mean_.clear();
  m2_.clear();
  obs_count_.clear();
  view_mask_.clear();
}

void IntensityLayer2D::ensureGrid(
  int width, int height, double origin_x, double origin_y, double resolution)
{
  if (width <= 0 || height <= 0 || resolution <= 0.0) {
    return;
  }
  if (!empty() && width == width_ && height == height_ &&
    std::abs(origin_x - origin_x_) < 1e-9 &&
    std::abs(origin_y - origin_y_) < 1e-9 &&
    std::abs(resolution - resolution_) < 1e-9)
  {
    return;
  }

  const std::size_t new_n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<float> new_mean(new_n, 0.0f);
  std::vector<float> new_m2(new_n, 0.0f);
  std::vector<std::uint8_t> new_obs(new_n, 0u);
  std::vector<std::uint8_t> new_mask(new_n, 0u);

  if (!empty() && std::abs(resolution - resolution_) < 1e-9) {
    const int dx = static_cast<int>(std::llround((origin_x_ - origin_x) / resolution));
    const int dy = static_cast<int>(std::llround((origin_y_ - origin_y) / resolution));
    for (int y = 0; y < height_; ++y) {
      const int ny = y + dy;
      if (ny < 0 || ny >= height) {
        continue;
      }
      for (int x = 0; x < width_; ++x) {
        const int nx = x + dx;
        if (nx < 0 || nx >= width) {
          continue;
        }
        const std::size_t oi = static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
          static_cast<std::size_t>(x);
        const std::size_t ni = static_cast<std::size_t>(ny) * static_cast<std::size_t>(width) +
          static_cast<std::size_t>(nx);
        new_mean[ni] = mean_[oi];
        new_m2[ni] = m2_[oi];
        new_obs[ni] = obs_count_[oi];
        new_mask[ni] = view_mask_[oi];
      }
    }
  }

  width_ = width;
  height_ = height;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  resolution_ = resolution;
  mean_ = std::move(new_mean);
  m2_ = std::move(new_m2);
  obs_count_ = std::move(new_obs);
  view_mask_ = std::move(new_mask);
}

void IntensityLayer2D::insertScan(const Pose2 & pose_in_map, const Scan & scan)
{
  if (empty() || !scan.hasIntensities()) {
    return;
  }
  const double inv_res = 1.0 / resolution_;
  const double c = std::cos(pose_in_map.theta);
  const double s = std::sin(pose_in_map.theta);
  const int px_bin = static_cast<int>(std::floor(pose_in_map.x / 0.25));
  const int py_bin = static_cast<int>(std::floor(pose_in_map.y / 0.25));
  const std::uint32_t pos_hash =
    (static_cast<std::uint32_t>(px_bin) * 73856093u) ^
    (static_cast<std::uint32_t>(py_bin) * 19349663u);

  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const float inten = scan.intensities[i];
    if (!std::isfinite(inten)) {
      continue;
    }
    const Vec2 & p = scan.points[i];
    if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
      continue;
    }
    const double wx = pose_in_map.x + c * p.x() - s * p.y();
    const double wy = pose_in_map.y + s * p.x() + c * p.y();
    const int ix = static_cast<int>(std::floor((wx - origin_x_) * inv_res));
    const int iy = static_cast<int>(std::floor((wy - origin_y_) * inv_res));
    if (ix < 0 || ix >= width_ || iy < 0 || iy >= height_) {
      continue;
    }
    const std::size_t idx = static_cast<std::size_t>(iy) * static_cast<std::size_t>(width_) +
      static_cast<std::size_t>(ix);

    // 8-bit 视角/位置多样化掩码：防止原地静止反复扫描把置信度堆满
    const double ray_ang = std::atan2(wy - pose_in_map.y, wx - pose_in_map.x);
    const std::uint32_t ang_bin = static_cast<std::uint32_t>(
      std::floor((ray_ang + M_PI) / (M_PI / 12.0))) & 31u;
    const std::uint8_t view_bit = static_cast<std::uint8_t>(1u << ((pos_hash ^ ang_bin) & 7u));
    if (obs_count_[idx] > 0u && (view_mask_[idx] & view_bit) != 0u) {
      // 同一视角仅轻微 EMA 平滑均值，不增加独立观测计数
      mean_[idx] = 0.9f * mean_[idx] + 0.1f * inten;
      continue;
    }
    view_mask_[idx] |= view_bit;
    const int n_prev = static_cast<int>(obs_count_[idx]);
    const int n_new = std::min(255, n_prev + 1);
    obs_count_[idx] = static_cast<std::uint8_t>(n_new);
    const float delta = inten - mean_[idx];
    mean_[idx] += delta / static_cast<float>(n_new);
    const float delta2 = inten - mean_[idx];
    m2_[idx] += delta * delta2;
  }
}

bool IntensityLayer2D::sampleWorld(
  double wx, double wy, double & mean_out, double & weight_out) const
{
  if (empty()) {
    return false;
  }
  const double gx = (wx - origin_x_) / resolution_ - 0.5;
  const double gy = (wy - origin_y_) / resolution_ - 0.5;
  const int x0 = static_cast<int>(std::floor(gx));
  const int y0 = static_cast<int>(std::floor(gy));
  if (x0 < 0 || y0 < 0 || x0 + 1 >= width_ || y0 + 1 >= height_) {
    return false;
  }
  const double fx = gx - static_cast<double>(x0);
  const double fy = gy - static_cast<double>(y0);
  const double bws[4] = {
    (1.0 - fx) * (1.0 - fy),
    fx * (1.0 - fy),
    (1.0 - fx) * fy,
    fx * fy,
  };
  const int xs[4] = {x0, x0 + 1, x0, x0 + 1};
  const int ys[4] = {y0, y0, y0 + 1, y0 + 1};

  double num = 0.0;
  double wsum = 0.0;
  double conf_sum = 0.0;
  for (int k = 0; k < 4; ++k) {
    const std::size_t idx =
      static_cast<std::size_t>(ys[k]) * static_cast<std::size_t>(width_) +
      static_cast<std::size_t>(xs[k]);
    const std::uint8_t cnt = obs_count_[idx];
    if (cnt == 0u) {
      continue;
    }
    const double var = (cnt > 1u) ?
      static_cast<double>(m2_[idx]) / static_cast<double>(cnt - 1u) : 0.0;
    const double obs_conf = std::min(1.0, static_cast<double>(cnt) / 3.0);
    const double var_conf = 1.0 / (1.0 + var / 100.0);
    const double cw = obs_conf * var_conf;
    num += bws[k] * cw * static_cast<double>(mean_[idx]);
    wsum += bws[k] * cw;
    conf_sum += bws[k] * cw;
  }
  if (wsum < 1e-6) {
    return false;
  }
  mean_out = num / wsum;
  weight_out = conf_sum;
  return true;
}

bool IntensityLayer2D::cellStats(
  int ix, int iy, double & mean_out, double & std_out, int & obs_out) const
{
  if (empty() || ix < 0 || ix >= width_ || iy < 0 || iy >= height_) {
    return false;
  }
  const std::size_t idx = static_cast<std::size_t>(iy) * static_cast<std::size_t>(width_) +
    static_cast<std::size_t>(ix);
  if (obs_count_[idx] == 0u) {
    return false;
  }
  obs_out = static_cast<int>(obs_count_[idx]);
  mean_out = static_cast<double>(mean_[idx]);
  std_out = (obs_out > 1) ?
    std::sqrt(std::max(0.0, static_cast<double>(m2_[idx]) / static_cast<double>(obs_out - 1))) :
    0.0;
  return true;
}

IntensityRefineResult IntensityLayer2D::refineAlongDirection(
  const Pose2 & pose_in_map,
  const Scan & scan,
  const Eigen::Vector2d & tangent_dir,
  const IntensityFrontendConfig & cfg) const
{
  IntensityRefineResult res;
  if (empty() || !scan.hasIntensities()) {
    res.reason = IntensityRefineReason::kInsufficientPoints;
    return res;
  }
  const double tnorm = tangent_dir.norm();
  if (!std::isfinite(tnorm) || tnorm < 1e-9) {
    res.reason = IntensityRefineReason::kInsufficientPoints;
    return res;
  }
  const Eigen::Vector2d tdir = tangent_dir / tnorm;
  const Eigen::Vector2d ndir(-tdir.y(), tdir.x());

  const double c = std::cos(pose_in_map.theta);
  const double s = std::sin(pose_in_map.theta);
  std::vector<EvalSample> all_samples;
  std::vector<EvalSample> left_samples;
  std::vector<EvalSample> right_samples;
  all_samples.reserve(scan.points.size());

  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const float inten = scan.intensities[i];
    if (!std::isfinite(inten)) {
      continue;
    }
    const Vec2 & p = scan.points[i];
    if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
      continue;
    }
    const double wx = pose_in_map.x + c * p.x() - s * p.y();
    const double wy = pose_in_map.y + s * p.x() + c * p.y();
    const double lat = (wx - pose_in_map.x) * ndir.x() + (wy - pose_in_map.y) * ndir.y();
    EvalSample es{wx, wy, static_cast<double>(inten), lat};
    all_samples.push_back(es);
    if (lat > 0.25) {
      left_samples.push_back(es);
    } else if (lat < -0.25) {
      right_samples.push_back(es);
    }
  }

  const PeakSearchOut full_out = run1dSearch(*this, all_samples, tdir, cfg, cfg.min_points);
  res.ncc_score = full_out.best_ncc;
  res.peak_margin = full_out.peak_margin;
  res.used_points = full_out.used_points;
  if (!full_out.valid) {
    res.reason = full_out.reason;
    return res;
  }

  // 第三道硬锁：左右双侧墙一致性校验（仅当两侧均具备有效纹理时要求两墙最优位移一致）
  const int side_min_pts = std::max(8, cfg.min_points / 2);
  if (static_cast<int>(left_samples.size()) >= side_min_pts &&
    static_cast<int>(right_samples.size()) >= side_min_pts)
  {
    const PeakSearchOut l_out = run1dSearch(*this, left_samples, tdir, cfg, side_min_pts);
    const PeakSearchOut r_out = run1dSearch(*this, right_samples, tdir, cfg, side_min_pts);
    if (l_out.valid && r_out.valid &&
      std::abs(l_out.best_delta - r_out.best_delta) > cfg.max_wall_disagree_m)
    {
      res.reason = IntensityRefineReason::kWallDisagree;
      return res;
    }
  }

  res.accepted = true;
  res.delta_s_m = full_out.best_delta;
  const double quality = std::clamp(full_out.best_ncc, 0.3, 1.0);
  res.sigma_s_m = cfg.base_sigma_m / quality;
  res.reason = IntensityRefineReason::kAccepted;
  return res;
}

bool IntensityLayer2D::saveToFile(
  const std::string & path,
  std::uint64_t map_hash,
  const std::string & calib_tag,
  std::string & err) const
{
  if (empty()) {
    err = "intensity layer is empty";
    return false;
  }
  std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
  if (!ofs.is_open()) {
    err = "failed to open intensity layer for write: " + path;
    return false;
  }
  float min_v = std::numeric_limits<float>::max();
  float max_v = std::numeric_limits<float>::lowest();
  for (std::size_t i = 0; i < obs_count_.size(); ++i) {
    if (obs_count_[i] > 0u) {
      min_v = std::min(min_v, mean_[i]);
      max_v = std::max(max_v, mean_[i]);
    }
  }
  if (min_v > max_v) {
    min_v = 0.0f;
    max_v = 1.0f;
  }
  const float span = std::max(1e-5f, max_v - min_v);
  const std::uint32_t calib_len = static_cast<std::uint32_t>(calib_tag.size());
  const std::int32_t w32 = static_cast<std::int32_t>(width_);
  const std::int32_t h32 = static_cast<std::int32_t>(height_);

  ofs.write(kMagic, 4);
  ofs.write(reinterpret_cast<const char *>(&kFormatVersion), sizeof(kFormatVersion));
  ofs.write(reinterpret_cast<const char *>(&map_hash), sizeof(map_hash));
  ofs.write(reinterpret_cast<const char *>(&calib_len), sizeof(calib_len));
  if (calib_len > 0u) {
    ofs.write(calib_tag.data(), static_cast<std::streamsize>(calib_len));
  }
  ofs.write(reinterpret_cast<const char *>(&w32), sizeof(w32));
  ofs.write(reinterpret_cast<const char *>(&h32), sizeof(h32));
  ofs.write(reinterpret_cast<const char *>(&origin_x_), sizeof(origin_x_));
  ofs.write(reinterpret_cast<const char *>(&origin_y_), sizeof(origin_y_));
  ofs.write(reinterpret_cast<const char *>(&resolution_), sizeof(resolution_));
  ofs.write(reinterpret_cast<const char *>(&min_v), sizeof(min_v));
  ofs.write(reinterpret_cast<const char *>(&max_v), sizeof(max_v));

  std::vector<std::uint8_t> packed(obs_count_.size() * 3u, 0u);
  for (std::size_t i = 0; i < obs_count_.size(); ++i) {
    const std::uint8_t cnt = obs_count_[i];
    if (cnt == 0u) {
      continue;
    }
    const float norm_m = std::clamp((mean_[i] - min_v) / span, 0.0f, 1.0f);
    const float std_v = (cnt > 1u) ?
      std::sqrt(std::max(0.0f, m2_[i] / static_cast<float>(cnt - 1u))) : 0.0f;
    const float norm_s = std::clamp(std_v / span, 0.0f, 1.0f);
    packed[3u * i + 0u] = static_cast<std::uint8_t>(std::lround(norm_m * 255.0f));
    packed[3u * i + 1u] = static_cast<std::uint8_t>(std::lround(norm_s * 255.0f));
    packed[3u * i + 2u] = cnt;
  }
  ofs.write(reinterpret_cast<const char *>(packed.data()),
    static_cast<std::streamsize>(packed.size()));
  if (!ofs.good()) {
    err = "write failed for intensity layer: " + path;
    return false;
  }
  return true;
}

bool IntensityLayer2D::loadFromFile(
  const std::string & path,
  std::uint64_t expected_map_hash,
  const std::string & expected_calib_tag,
  std::string & err)
{
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    err = "failed to open intensity layer: " + path;
    return false;
  }
  char magic[4] = {};
  std::uint32_t ver = 0u;
  std::uint64_t map_hash = 0u;
  std::uint32_t calib_len = 0u;
  ifs.read(magic, 4);
  ifs.read(reinterpret_cast<char *>(&ver), sizeof(ver));
  ifs.read(reinterpret_cast<char *>(&map_hash), sizeof(map_hash));
  ifs.read(reinterpret_cast<char *>(&calib_len), sizeof(calib_len));
  if (!ifs.good() || std::memcmp(magic, kMagic, 4) != 0 || ver != kFormatVersion ||
    calib_len > 1024u)
  {
    err = "invalid intensity layer header";
    return false;
  }
  std::string calib_tag(calib_len, '\0');
  if (calib_len > 0u) {
    ifs.read(calib_tag.data(), static_cast<std::streamsize>(calib_len));
  }
  if (expected_map_hash != 0u && map_hash != expected_map_hash) {
    err = "intensity layer map_hash mismatch";
    return false;
  }
  if (!expected_calib_tag.empty() && calib_tag != expected_calib_tag) {
    err = "intensity layer calib_tag mismatch";
    return false;
  }

  std::int32_t w32 = 0;
  std::int32_t h32 = 0;
  double ox = 0.0;
  double oy = 0.0;
  double res = 0.0;
  float min_v = 0.0f;
  float max_v = 0.0f;
  ifs.read(reinterpret_cast<char *>(&w32), sizeof(w32));
  ifs.read(reinterpret_cast<char *>(&h32), sizeof(h32));
  ifs.read(reinterpret_cast<char *>(&ox), sizeof(ox));
  ifs.read(reinterpret_cast<char *>(&oy), sizeof(oy));
  ifs.read(reinterpret_cast<char *>(&res), sizeof(res));
  ifs.read(reinterpret_cast<char *>(&min_v), sizeof(min_v));
  ifs.read(reinterpret_cast<char *>(&max_v), sizeof(max_v));
  if (!ifs.good() || w32 <= 0 || h32 <= 0 || res <= 0.0 ||
    static_cast<std::uint64_t>(w32) * static_cast<std::uint64_t>(h32) > 40000000ull)
  {
    err = "invalid intensity layer grid metadata";
    return false;
  }

  const std::size_t n = static_cast<std::size_t>(w32) * static_cast<std::size_t>(h32);
  std::vector<std::uint8_t> packed(n * 3u, 0u);
  ifs.read(reinterpret_cast<char *>(packed.data()), static_cast<std::streamsize>(packed.size()));
  if (!ifs.good()) {
    err = "truncated intensity layer payload";
    return false;
  }

  width_ = w32;
  height_ = h32;
  origin_x_ = ox;
  origin_y_ = oy;
  resolution_ = res;
  mean_.assign(n, 0.0f);
  m2_.assign(n, 0.0f);
  obs_count_.assign(n, 0u);
  view_mask_.assign(n, 0u);
  const float span = std::max(1e-5f, max_v - min_v);
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t cnt = packed[3u * i + 2u];
    if (cnt == 0u) {
      continue;
    }
    obs_count_[i] = cnt;
    mean_[i] = min_v + (static_cast<float>(packed[3u * i + 0u]) / 255.0f) * span;
    const float std_v = (static_cast<float>(packed[3u * i + 1u]) / 255.0f) * span;
    m2_[i] = (cnt > 1u) ? (std_v * std_v * static_cast<float>(cnt - 1u)) : 0.0f;
  }
  return true;
}

}  // namespace sloc
