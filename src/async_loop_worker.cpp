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

#include "scan_localizer/async_loop_worker.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#endif

namespace sloc
{

AsyncLoopWorker::AsyncLoopWorker(LoopWorkerConfig cfg)
: cfg_(std::move(cfg))
{
  worker_ = std::thread(&AsyncLoopWorker::worker_loop, this);
}

AsyncLoopWorker::~AsyncLoopWorker()
{
  {
    std::lock_guard<std::mutex> lk(mtx_);
    stop_ = true;
    has_pending_ = false;
  }
  job_cv_.notify_all();
  idle_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void AsyncLoopWorker::apply_thread_isolation()
{
#if defined(__linux__)
  if (!cfg_.cpu_affinity.empty()) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    for (int cpu : cfg_.cpu_affinity) {
      if (cpu >= 0 && cpu < CPU_SETSIZE) {
        CPU_SET(cpu, &cpuset);
      }
    }
    (void)pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
  }
  if (cfg_.nice_value != 0) {
    (void)setpriority(PRIO_PROCESS, 0, cfg_.nice_value);
  }
#endif
}

Eigen::Matrix3d AsyncLoopWorker::covarianceToInfo(const Cov3 & cov, double scale)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(0.5 * (cov + cov.transpose()));
  if (eig.info() != Eigen::Success) {
    return Eigen::Matrix3d::Identity() * 50.0 * scale;
  }
  Eigen::Vector3d inv_vals;
  for (int k = 0; k < 3; ++k) {
    const double v = std::clamp(eig.eigenvalues()(k), 1e-4, 25.0);
    inv_vals(k) = scale / v;
  }
  return eig.eigenvectors() * inv_vals.asDiagonal() * eig.eigenvectors().transpose();
}

std::uint64_t AsyncLoopWorker::submit(LoopJob job)
{
  std::uint64_t id = 0;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (has_pending_) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    id = next_id_++;
    job.request_id = id;
    job.epoch = epoch_;
    pending_job_ = std::move(job);
    has_pending_ = true;
    busy_.store(true, std::memory_order_release);
  }
  job_cv_.notify_one();
  return id;
}

std::vector<LoopWorkerResult> AsyncLoopWorker::drain_results()
{
  std::vector<LoopWorkerResult> out;
  std::lock_guard<std::mutex> lk(mtx_);
  while (!results_.empty()) {
    if (results_.front().epoch == epoch_) {
      out.push_back(std::move(results_.front()));
    }
    results_.pop_front();
  }
  return out;
}

bool AsyncLoopWorker::wait_idle(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(mtx_);
  return idle_cv_.wait_for(
    lk,
    std::chrono::milliseconds(std::max(1, timeout_ms)),
    [&]() {return !has_pending_ && !running_;});
}

void AsyncLoopWorker::invalidate()
{
  {
    std::lock_guard<std::mutex> lk(mtx_);
    ++epoch_;
    if (has_pending_) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      has_pending_ = false;
    }
    results_.clear();
  }
  idle_cv_.notify_all();
}

void AsyncLoopWorker::worker_loop()
{
  apply_thread_isolation();

  // 每个工作线程独享一个 ComposedMatcher 实例，零锁竞争
  ComposedMatcher matcher(
    std::make_shared<CorrelativeMatcher>(),
    std::make_shared<FieldGnMatcher>());

  while (true) {
    LoopJob job;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      job_cv_.wait(lk, [&]() {return stop_ || has_pending_;});
      if (stop_) {
        break;
      }
      job = std::move(pending_job_);
      has_pending_ = false;
      running_ = true;
      busy_.store(true, std::memory_order_release);
    }

    const auto t0 = std::chrono::steady_clock::now();
    LoopWorkerResult res;
    res.request_id = job.request_id;
    res.epoch = job.epoch;
    res.kf_id = job.kf_id;

    for (const auto & cand : job.candidates) {
      if (!cand.field || !cand.field->valid()) {
        continue;
      }
      const MatchResult mr = matcher.match(
        *cand.field, cand.prior_in_sm, job.scan, job.match_opt);
      if (!mr.valid ||
        mr.score < job.min_score ||
        mr.inlier_ratio < job.min_inlier_ratio)
      {
        continue;
      }
      // 拒绝沿长走廊等 1D 几何退化方向的虚假闭环（要求 2D 平移方向均充分可观）
      const Eigen::Matrix2d cov_block = mr.covariance.topLeftCorner(2, 2);
      const Eigen::Matrix2d cov_xy = 0.5 * (cov_block + cov_block.transpose());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig_cov(cov_xy);
      if (eig_cov.info() != Eigen::Success) {
        continue;
      }
      const double cov_min = std::max(1e-5, eig_cov.eigenvalues()(0));
      const double cov_max = eig_cov.eigenvalues()(1);
      if (cov_max > job.max_cov_eig || cov_max > 10.0 * cov_min) {
          continue;
      }
      const BeamPhysicsStats bp = evaluate_beam_physics(
        *cand.field, mr.pose, job.scan, job.match_opt.inlier_gate,
        /*check_occupied=*/true);
      if (bp.wall_visibility < job.min_visibility) {
          continue;
      }

      PoseEdge2D edge;
      edge.from_id = cand.anchor_kf_id;
      edge.to_id = job.kf_id;
      edge.measurement = cand.anchor_pose_at_creation.inverse() * mr.pose;
      edge.information = covarianceToInfo(mr.covariance, job.info_scale);
      edge.is_loop_closure = true;

      res.found = true;
      res.edge = edge;
      res.score = mr.score;
      res.visibility = bp.wall_visibility;
      break;
    }

    const auto t1 = std::chrono::steady_clock::now();
    res.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    completed_.fetch_add(1, std::memory_order_relaxed);
    if (res.found) {
      found_.fetch_add(1, std::memory_order_relaxed);
    }

    bool notify_idle = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (res.epoch == epoch_ && res.found) {
        if (results_.size() >= cfg_.max_queued_results) {
          results_.pop_front();
        }
        results_.push_back(std::move(res));
      }
      running_ = false;
      if (!has_pending_) {
        busy_.store(false, std::memory_order_release);
        notify_idle = true;
      }
    }
    if (notify_idle) {
      idle_cv_.notify_all();
    }
  }
}

}  // namespace sloc
