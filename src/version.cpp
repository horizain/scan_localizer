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

#include "scan_localizer/version.hpp"

#include "scan_localizer/version_info.hpp"

namespace sloc
{

namespace
{

#if defined(__GNUC__) || defined(__clang__)
#define SLOC_USED __attribute__((used))
#else
#define SLOC_USED
#endif

// 显式保留在只读数据段，确保 `strings <binary> | grep version` 始终可检索
SLOC_USED volatile const char * const kRetainedVersionBanner =
  detail::kBuildVersionBanner;

}  // namespace

const char * semver_string()
{
  return detail::kBuildVersion;
}

const char * git_commit_string()
{
  return detail::kBuildGitCommit;
}

const char * dirty_hash_string()
{
  return detail::kBuildDirtyHash;
}

const char * version_string()
{
  return detail::kBuildFullVersion;
}

const char * version_banner()
{
  return detail::kBuildVersionBanner;
}

bool is_dirty_build()
{
  return detail::kBuildIsDirty;
}

}  // namespace sloc
