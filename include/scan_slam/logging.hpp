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
// 无 ROS 核心日志回调钩子（供 ROS 节点或外部桥接宿主接管内部告警/错误诊断）
// ============================================================================
#include <functional>
#include <string>

namespace sloc
{

enum class LogLevel
{
  kDebug = 0,
  kInfo = 1,
  kWarn = 2,
  kError = 3,
};

using LogCallback =
  std::function<void(LogLevel level, const char * tag, const std::string & message)>;

// 注册全局日志回调（线程安全；传 nullptr 恢复默认静默模式）
void set_log_callback(LogCallback cb);

// 核心模块内部调用：未注册回调时近零开销直接返回
void log_message(LogLevel level, const char * tag, const std::string & message);

}  // namespace sloc
