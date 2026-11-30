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
// scan_localizer 稳定核心公共 API 聚合入口（零 ROS 依赖）
//
// 供外部无 ROS 宿主（如 scan_localizer_sdp_bridge 或嵌入式独立进程）单头引入，
// 明确区分稳定核心接口与仿真/实验/ROS 节点头（sim_world / particle_filter /
// localizer_node）。
// ============================================================================
#include "scan_localizer/async_global_worker.hpp"
#include "scan_localizer/async_loop_worker.hpp"
#include "scan_localizer/blackbox_recorder.hpp"
#include "scan_localizer/localizer_core.hpp"
#include "scan_localizer/localizer_pipeline.hpp"
#include "scan_localizer/logging.hpp"
#include "scan_localizer/map_field.hpp"
#include "scan_localizer/map_io.hpp"
#include "scan_localizer/mapper_core.hpp"
#include "scan_localizer/mapper_pipeline.hpp"
#include "scan_localizer/matchers.hpp"
#include "scan_localizer/odom_sync_buffer.hpp"
#include "scan_localizer/online_calib_monitor.hpp"
#include "scan_localizer/pose_graph_2d.hpp"
#include "scan_localizer/pose_persistence.hpp"
#include "scan_localizer/scan_filter.hpp"
#include "scan_localizer/se2.hpp"
#include "scan_localizer/semantic_zone.hpp"
#include "scan_localizer/submap_grid.hpp"
#include "scan_localizer/version.hpp"
