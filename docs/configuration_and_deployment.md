# 分层配置、Launch 启动与嵌入式部署指南

`scan_slam` 采用**四层叠加参数体系**（Base 基线 → Profile 差量 → Site 单机覆写 → 启动时命令行覆写），确保同一套代码可在 x86 工控机、RK3588 与 2 GB 内存 RK3399 之间无缝切换，同时把“通用算法默认值”与“单机硬件外参/平台限流”彻底解耦。

---

## 一、四层参数叠加机制

`launch/localizer.launch.py` 与 `launch/mapper.launch.py` 按严格顺序加载参数（后加载者覆盖先加载者）：

```text
[1] Base 基线配置           config/localizer.yaml 或 config/mapper.yaml（与 C++ declare_parameter 100% 一致）
       ▼
[2] Profile 场景/硬件差量   profile:=prod | rk3399 | dual_lidar_agv（定位） 或 lite | pro | max（建图）
       ▼
[3] Site 单机交付覆写       override_params_file:=/etc/robot/site_override.yaml（外参/地图路径/持久目录）
       ▼
[4] Runtime 启动参数        autostart:=true / use_sim_time:=false / namespace:=robot1
```

> **CI 强约束**：`test/test_config_consistency.py` 在每次 PR 的 CI 中自动双向校验 `config/localizer.yaml`、`config/mapper.yaml` 与 C++ 节点参数声明的一致性，杜绝“文档/YAML 里写了参数但代码未声明”的漂移问题。

---

## 二、配置文件与 Profile 速查

### 2.1 定位（`scan_localizer`）配置层

| 文件 | `profile:=` 取值 | 核心变更内容 | 适用场景 |
| :--- | :--- | :--- | :--- |
| `config/localizer.yaml` | （默认基线） | 全量默认参数：`composed` 匹配器、`scan_subsample: 2`、4D EKF、资源治理开启 | 开发调试与所有 Profile 底座 |
| `config/localizer_prod.yaml` | `prod` | 开启 `enable_bond: true`、加固状态机（`recover_confirm_frames: 2`、`scan_timeout: 2.0`）、`map_max_memory_mb: 512`、黑匣子与位姿持久化至 `/var/log` `/var/lib`、开启 `online_calib_enabled: true` | 标准量产机器人 |
| `config/profiles/rk3399.yaml` | `rk3399`（自动叠加 `prod`） | 绑定后台全局搜索至小核 `[0, 1]` + `nice=15`、`global_beams_subsample: 5`、`map_max_memory_mb: 384`、`map_release_before_load: true`、建图闭环缓存上限 `12` | RK3399 / RPi4 等 2 GB 嵌入式板卡 |
| `config/profiles/dual_lidar_agv.yaml` | `dual_lidar_agv`（自动叠加 `prod`） | `scan_topics: ["scan_front", "scan_rear"]`、`multi_scan_sync_window_s: 0.15`、`use_imu: true`、`scan_self_crop_radius: 0.45` | 双斜对角 2D 激光工业 AGV |
| `config/profiles/site_override.example.yaml` | `override_params_file:=...` | 仅覆写单机 5–10 项差异参数（`map_yaml`、`laser_x/y/theta`、`use_imu`、持久目录） | 产线“一机一档”交付模板 |

### 2.2 建图（`scan_mapper`）配置层

| 文件 | `profile:=` 取值 | 分辨率 | 激光采样 | 闭环场 LRU | 核心定位 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `config/mapper.yaml` | （默认基线） | 5 cm | `scan_subsample: 1` | 32 | 全量默认参数，开启异步粗精分离闭环、`auto_record_max_file_mb: 0` |
| `config/mapper_prod.yaml` | 显式传入 `override_params_file` | 5 cm | 1 | 16 | 开启 `enable_bond`、`final_map_reproject: true`、持久目录黑匣子与自动录制、开启 UDS `/tmp/scan_slam_mapper.sock` |
| `config/profiles/lite_mapper.yaml` | `lite` | 5 cm | `2` | 16 | 轻量低功耗平台，闭环线程绑核 `[4, 5]` + `nice=10` |
| `config/profiles/pro_mapper.yaml` | `pro` | 5 cm | `1` | 48 | 标准万平米级（≥ 10,000 m²）实时高精度建图，闭环线程绑核 `[4, 5, 6, 7]` + `nice=5` |
| `config/profiles/max_mapper.yaml` | `max` | **2.5 cm**（闭环场解耦 5 cm） | `1` | 64 | 高算力平台万平米级 2.5 cm 超精细建图与对接地图导出 |

---

## 三、Launch 文件与启动示例

仓库在 `launch/` 下提供 4 个标准 ROS 2 Jazzy 启动文件，全部支持组件容器模式（`use_composition:=true`，默认）与独立进程模式（`use_composition:=false`）：

```bash
# 1. 定位端到端仿真演示（零硬件）
ros2 launch scan_slam demo.launch.py
ros2 launch scan_slam demo.launch.py use_composition:=false

# 2. 建图端到端仿真演示（零硬件）
ros2 launch scan_slam mapper_demo.launch.py save_map_path:=/tmp/demo_map

# 3. 生产定位启动（由 Nav2 lifecycle_manager 托管时保持默认 autostart:=false）
ros2 launch scan_slam localizer.launch.py \
  profile:=prod \
  override_params_file:=/etc/robot/site_override.yaml

# 4. RK3399 定位 + 单机自启调试
ros2 launch scan_slam localizer.launch.py \
  profile:=rk3399 \
  override_params_file:=/etc/robot/site_override.yaml \
  autostart:=true

# 5. 万平米级 Pro 档位建图 + 量产安全层（含 UDS 控制面与持久录制）
ros2 launch scan_slam mapper.launch.py \
  profile:=pro \
  override_params_file:=$(ros2 pkg prefix scan_slam)/share/scan_slam/config/mapper_prod.yaml \
  autostart:=true
```

---

## 四、ROS 2 接口速查（话题 / 服务 / TF）

### 4.1 `scan_localizer_node`（定位生命周期节点）

| 方向 | 名称 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| 订阅 | `map`（或参数 `map_yaml`） | `nav_msgs/OccupancyGrid` | `transient_local` 静态地图，或直载本地 `.yaml` 免 `map_server` |
| 订阅 | `scan`（或多雷达 `scan_topics`） | `sensor_msgs/LaserScan` | `SensorDataQoS`；优先查 TF2 3D 外参并投影到 2D，回退 `laser_x/y/theta` |
| 订阅 | `odom`（可选） | `nav_msgs/Odometry` | 优先查 TF2 `odom→base_link`，回退时间戳环形缓冲插值；无里程计可运行 |
| 订阅 | `imu`（可选） | `sensor_msgs/Imu` | `use_imu: true` 时驱动 4D EKF 在线估计陀螺零偏 `b_g` |
| 订阅 | `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz `2D Pose Estimate` |
| 订阅 | `localizer/map_path` | `std_msgs/String` | YAML 地图运行期热切换 |
| 订阅 | `localizer/global_hypotheses` | `geometry_msgs/PoseArray` | 外部视觉 / 二维码 / UWB 候选位姿云注入 |
| 发布 | `TF: map → odom` | `tf2_msgs/TFMessage` | 扫描时刻对齐 + `transform_tolerance` 展期 + `tf_publish_rate` 保活 |
| 发布 | `localizer/pose` / `localizer/status` / `/diagnostics` | Pose / String / DiagnosticArray | 位姿协方差、状态机指标与 6 维整机健康诊断 |
| 服务 | `localizer/set_fine_mode` | `std_srvs/SetBool` | 热切换紧配置精修模式（`trim_dist=0.20, min_inlier_ratio=0.75`） |
| 服务 | `localizer/global_relocalize` | `std_srvs/Trigger` | 手动触发后台 B&B 全局重定位 |
| 服务 | `localizer/nomotion_update` | `std_srvs/Empty` | 静止状态下强制执行一帧激光观测更新 |

### 4.2 `scan_mapper_node`（建图生命周期节点）

- **订阅**：`scan`（或 `scan_topics` 多雷达同步融合）、`odom`（可选）、`imu`（可选，开启 `use_imu` / `enable_tilt_projection`）。
- **发布**：`map`（按 `map_publish_period_s` 周期发布 `nav_msgs/OccupancyGrid`）、`TF: map → odom`、`/diagnostics`。
- **保存与续建**：支持启动参数 `load_session_path` 加载 `.ssmap` 续建；运行期可通过 ROS 服务或 `tools/scan_slam_ctl.py -m save-map [--align]` / `save-session` 无阻塞导出。

---

## 五、资源治理、硬件准入与 ARM 大小核部署建议

### 5.1 内置资源治理与 6 维整机健康哨兵

- 默认开启 `enable_resource_governor: true` 与 `enable_active_shedding: true`：
  - 将前端实时线程优先调度至大核，后台线程（`smap_loop` 闭环、全局重定位、录制、黑匣子）降权隔离至小核；
  - 1 Hz 采集 6 维整机指标（CPU 降频与温度、Linux PSI `cpu/memory/io`、`iowait`/`D` 态线程/磁盘剩余空间、可用内存/Swap、`wakeup_jitter_ms`/负载、单调时钟跳变）；
  - 当整机 CPU ≥ 80%、`iowait` ≥ 15%、内存告急、激光帧间隔 ≥ 250 ms 或黑匣子落盘时，条件触发全系统 Top-N 外部进程抓拍；触发 `SYS_DISK_LOW` 时自动停止 `SLOCRAW1` 录制保护磁盘。

### 5.2 推荐硬件与底层传感器量化要求

| 模块 | 推荐准入指标 | 对应风险 |
| :--- | :--- | :--- |
| **轮速里程计** | 线/角尺度误差 ≤ 1%（产线红线 ≤ 3%）；直行固有偏航 < 1°/100 m | 降低长走廊开环航向累积 |
| **2D 激光雷达** | 装配公差 `|Δxy| ≤ 20 mm`、`\|Δθ\| ≤ 1.5°`（标定后残差 ≤ 5 mm / 0.2°）；水平度 ≤ 1° | 防止转弯双墙与旋转平移耦合漂移 |
| **IMU 陀螺仪** | 采样率 ≥ 50 Hz（抖动 < 10 ms）；Z 轴对齐误差 ≤ 2°；标度因数误差 ≤ 0.5% | 保证 4D EKF `gyro_bias` 快速收敛 |
| **时间同步** | LiDAR / Odom / IMU 共用单调时钟，相位滞后 ≤ 10 ms | 避免高速转向重影与外参标定失真 |
| **嵌入式主控（RK3399 / RK3588）** | 主定位/建图前端进程建议通过 systemd `CPUAffinity` 或 `taskset` 固定至大核，与小核后台线程物理隔离；配合 `./tools/setup_cgroup_v2.sh` 解锁硬限流 | 消除跨核抢占导致的 `SCAN_DT_ANOMALY` |
