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
// 编译期版本信息（语义版本号 + Git 短 commit + 本地未提交改动短哈希）
//
// 二进制内置可检索标识：
//   strings <binary> | grep -i version
//   -> scan_localizer_version=1.0.0+<git7>[-dirty.<hash7>]
// ============================================================================

namespace sloc
{

// 语义版本号（如 "1.0.0"）
const char * semver_string();

// Git 短提交号（7 位，非 Git 目录时为 "nogit"）
const char * git_commit_string();

// 若存在本地未提交改动，返回 7 位改动内容短哈希；干净工作区返回 ""
const char * dirty_hash_string();

// 完整版本串（如 "1.0.0+53f2586" 或 "1.0.0+53f2586-dirty.a1b2c3d"）
const char * version_string();

// 供 strings | grep version 检索的完整嵌入标识串
const char * version_banner();

bool is_dirty_build();

}  // namespace sloc
