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
// 断电记忆 / 冷启动锚点持久化（零 ROS 依赖，原子落盘 + 地图内容哈希校验）
//
// - 写盘：先写临时文件再 atomic rename，防止嵌入式掉电导致 JSON 半写损坏；
// - 读盘：严格校验 map_hash 与有限数值，换图或文件损坏时返回 false，调用方
//   安全回退全图 B&B 全局搜索。
// ============================================================================
#include <string>

#include "scan_slam/common/se2.hpp"

namespace sloc
{

struct PersistedPose
{
  std::string map_hash;
  Pose2 pose{};
  double stamp_s{0.0};
};

// 原子保存 (map_hash, pose, stamp_s) 到 JSON 文件
bool save_persisted_pose(
  const std::string & path,
  const std::string & map_hash,
  const Pose2 & pose,
  double stamp_s);

// 读取持久化位姿；若 expected_map_hash 非空且不匹配则返回 false
bool load_persisted_pose(
  const std::string & path,
  const std::string & expected_map_hash,
  PersistedPose & out);

}  // namespace sloc
