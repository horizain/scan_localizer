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

#include "scan_localizer/pose_persistence.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#include "scan_localizer/logging.hpp"
#include "scan_localizer/version.hpp"

namespace sloc
{

namespace
{

bool extract_json_string(
  const std::string & text, const std::string & key, std::string & out)
{
  const std::string pat = "\"" + key + "\"";
  const auto kpos = text.find(pat);
  if (kpos == std::string::npos) {return false;}
  const auto colon = text.find(':', kpos + pat.size());
  if (colon == std::string::npos) {return false;}
  const auto q1 = text.find('"', colon + 1);
  if (q1 == std::string::npos) {return false;}
  const auto q2 = text.find('"', q1 + 1);
  if (q2 == std::string::npos) {return false;}
  out = text.substr(q1 + 1, q2 - q1 - 1);
  return true;
}

bool extract_json_double(
  const std::string & text, const std::string & key, double & out)
{
  const std::string pat = "\"" + key + "\"";
  const auto kpos = text.find(pat);
  if (kpos == std::string::npos) {return false;}
  const auto colon = text.find(':', kpos + pat.size());
  if (colon == std::string::npos) {return false;}
  std::size_t start = colon + 1;
  while (start < text.size() &&
    (text[start] == ' ' || text[start] == '\t' || text[start] == '\n' || text[start] == '\r'))
  {
    ++start;
  }
  if (start >= text.size()) {return false;}
  try {
    std::size_t consumed = 0;
    const double val = std::stod(text.substr(start), &consumed);
    if (consumed == 0 || !std::isfinite(val)) {return false;}
    out = val;
    return true;
  } catch (...) {
    return false;
  }
}

}  // namespace

bool save_persisted_pose(
  const std::string & path,
  const std::string & map_hash,
  const Pose2 & pose,
  double stamp_s)
{
  if (path.empty() || map_hash.empty() ||
    !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
    !std::isfinite(pose.theta) || !std::isfinite(stamp_s))
  {
    return false;
  }
  namespace fs = std::filesystem;
  const fs::path dst(path);
  const fs::path parent = dst.parent_path();
  std::error_code ec;
  if (!parent.empty()) {
    fs::create_directories(parent, ec);
    if (ec) {
      log_message(
        LogLevel::kWarn, "PosePersistence",
        "failed to create directory for: " + path);
      return false;
    }
  }

  const fs::path tmp = dst.string() + ".tmp";
  bool write_ok = false;
  {
    std::ofstream ofs(tmp, std::ios::trunc);
    if (ofs.is_open()) {
      ofs << std::fixed << std::setprecision(6);
      ofs << "{\n"
          << "  \"version\": \"" << version_string() << "\",\n"
          << "  \"map_hash\": \"" << map_hash << "\",\n"
          << "  \"stamp_s\": " << stamp_s << ",\n"
          << "  \"x\": " << pose.x << ",\n"
          << "  \"y\": " << pose.y << ",\n"
          << "  \"theta\": " << wrap_angle(pose.theta) << "\n"
          << "}\n";
      ofs.flush();
      write_ok = ofs.good();
    }
  }
  if (!write_ok) {
    fs::remove(tmp, ec);
    log_message(
      LogLevel::kWarn, "PosePersistence",
      "failed to write temporary pose file: " + tmp.string());
    return false;
  }
  fs::rename(tmp, dst, ec);
  if (ec) {
    fs::remove(tmp, ec);
    log_message(
      LogLevel::kWarn, "PosePersistence",
      "failed to atomically rename pose file: " + path);
    return false;
  }
  return true;
}

bool load_persisted_pose(
  const std::string & path,
  const std::string & expected_map_hash,
  PersistedPose & out)
{
  out = PersistedPose{};
  if (path.empty()) {return false;}
  std::ifstream ifs(path);
  if (!ifs.is_open()) {return false;}
  std::ostringstream oss;
  oss << ifs.rdbuf();
  const std::string text = oss.str();
  if (text.empty()) {return false;}

  std::string mhash;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double stamp_s = 0.0;
  if (!extract_json_string(text, "map_hash", mhash) || mhash.empty() ||
    !extract_json_double(text, "x", x) ||
    !extract_json_double(text, "y", y) ||
    !extract_json_double(text, "theta", theta) ||
    !extract_json_double(text, "stamp_s", stamp_s))
  {
    log_message(
      LogLevel::kWarn, "PosePersistence",
      "corrupt persisted pose file: " + path);
    return false;
  }
  if (!expected_map_hash.empty() && mhash != expected_map_hash) {
    log_message(
      LogLevel::kInfo, "PosePersistence",
      "persisted pose map_hash mismatch (" + mhash + " != " + expected_map_hash + ")");
    return false;
  }
  out.map_hash = std::move(mhash);
  out.pose = Pose2(x, y, wrap_angle(theta));
  out.stamp_s = stamp_s;
  return true;
}

}  // namespace sloc
