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
// thread_utils.hpp —— 轻量跨平台线程命名与 CPU 计时原语（零 ROS 依赖）
//
// · Linux 线程命名：pthread_setname_np / pthread_getname_np（自动截断至 15 字符）
// · Linux 线程 CPU 计时：clock_gettime(CLOCK_THREAD_CPUTIME_ID) 精确度量当前线程
//   实际消耗的 CPU 时间（不含睡眠与锁等待），便于诊断输出与算力监控。
// ============================================================================
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <string>
#include <string_view>

#if defined(__linux__)
#include <pthread.h>
#include <time.h>
#endif

namespace sloc
{

inline constexpr std::size_t kMaxOsThreadNameLen = 15;

// 设置当前 OS 线程名（超长自动截断至 15 字节；空名忽略）
inline bool set_current_thread_name(std::string_view name)
{
  if (name.empty()) {
    return false;
  }
#if defined(__linux__)
  char buf[kMaxOsThreadNameLen + 1];
  const std::size_t n = std::min(name.size(), kMaxOsThreadNameLen);
  std::memcpy(buf, name.data(), n);
  buf[n] = '\0';
  return pthread_setname_np(pthread_self(), buf) == 0;
#else
  (void)name;
  return false;
#endif
}

// 读取当前 OS 线程名（非 Linux 返回空串）
inline std::string get_current_thread_name()
{
#if defined(__linux__)
  char buf[kMaxOsThreadNameLen + 1];
  std::memset(buf, 0, sizeof(buf));
  if (pthread_getname_np(pthread_self(), buf, sizeof(buf)) == 0) {
    return std::string(buf);
  }
#endif
  return {};
}

// 读取当前线程累计消耗的 CPU 时间 (ms)；非 Linux 回退单调墙钟
inline double thread_cpu_time_ms()
{
#if defined(__linux__)
  struct timespec ts {};
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0) {
    return static_cast<double>(ts.tv_sec) * 1e3 +
           static_cast<double>(ts.tv_nsec) * 1e-6;
  }
#endif
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration<double, std::milli>(now).count();
}

// 轻量线程级 CPU 计时器（基于 CLOCK_THREAD_CPUTIME_ID，剔除睡眠与阻塞等待）
class ThreadCpuTimer
{
public:
  ThreadCpuTimer()
  : start_ms_(thread_cpu_time_ms()) {}

  double elapsed_ms() const
  {
    const double dt = thread_cpu_time_ms() - start_ms_;
    return dt > 0.0 ? dt : 0.0;
  }

private:
  double start_ms_{0.0};
};

// RAII 作用域线程名：进入作用域时切换 OS 线程名，离开时自动恢复原名
class ScopedThreadName
{
public:
  explicit ScopedThreadName(std::string_view name)
  {
    if (name.empty()) {
      return;
    }
    prev_name_ = get_current_thread_name();
    if (!prev_name_.empty() && prev_name_ != name) {
      active_ = set_current_thread_name(name);
    } else if (prev_name_.empty()) {
      active_ = set_current_thread_name(name);
    }
  }

  ~ScopedThreadName()
  {
    if (active_ && !prev_name_.empty()) {
      (void)set_current_thread_name(prev_name_);
    }
  }

  ScopedThreadName(const ScopedThreadName &) = delete;
  ScopedThreadName & operator=(const ScopedThreadName &) = delete;

private:
  std::string prev_name_;
  bool active_{false};
};

}  // namespace sloc
