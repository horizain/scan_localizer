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

#include "scan_slam/common/logging.hpp"

#include <atomic>
#include <mutex>
#include <utility>

namespace sloc
{

namespace
{

std::mutex & log_mutex()
{
  static std::mutex mtx;
  return mtx;
}

LogCallback & log_sink()
{
  static LogCallback sink;
  return sink;
}

std::atomic<bool> & log_enabled()
{
  static std::atomic<bool> flag{false};
  return flag;
}

}  // namespace

void set_log_callback(LogCallback cb)
{
  std::lock_guard<std::mutex> lk(log_mutex());
  log_enabled().store(static_cast<bool>(cb), std::memory_order_release);
  log_sink() = std::move(cb);
}

void log_message(LogLevel level, const char * tag, const std::string & message)
{
  if (!log_enabled().load(std::memory_order_acquire)) {
    return;
  }
  LogCallback cb_copy;
  {
    std::lock_guard<std::mutex> lk(log_mutex());
    cb_copy = log_sink();
  }
  if (cb_copy) {
    cb_copy(level, tag != nullptr ? tag : "sloc", message);
  }
}

}  // namespace sloc
