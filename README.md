# scan_slam —— 生产级 2D 激光定位与万平米级建图

一套**实验驱动设计**、可直接产品化的室内移动机器人 2D 激光定位与万平米级建图方案。面向 2D 激光雷达 + 嵌入式主控（RK3399 / RK3588）场景，兼顾确定性高精度、退化安全性、资源治理与可控算力预算。

- **算法核心零 ROS 依赖**（纯 C++20 + Eigen），可独立单测、独立交叉编译（x86_64 / ARM64 NEON）
- **五种匹配器 + 粒子滤波**全部实现并在统一基准下对比（**E1–E10**，见下文）
- **4 状态各向异性 EKF** `[x, y, θ, b_g]^T`：在线估计陀螺零偏 `b_g`，支持有/无里程计运行、多假设验证恢复与主动绑架检测
- **万平米级子图位姿图建图引擎 `scan_mapper`**：1 B/格冻结子图压缩、空间体素粗搜 + 全量点云精修异步闭环、收尾同步闭环补检、一键主轴拉平（`auto_align`）与 `.ssmap` 多会话续建
- **内置资源治理与零 ROS 运维体系**：6 维整机健康哨兵、条件触发外部进程抓拍、`SLOCRAW1` 无损录制、`SLOCBB03` 黑匣子事故包与零依赖 CLI/TUI 仪表盘（`tools/scan_slam_ctl.py`）
- **ROS 2 Jazzy 生命周期组件节点**（默认 `autostart: false` 对齐 Nav2 `lifecycle_manager`），配备 **7 路 GitHub Actions CI**（Lint、WError 核心单测、ASan/UBSan、TSan、ARM64 NEON 交叉编译、ROS 2 Jazzy 全套测试与 `clang-tidy`）

![scan_slam 系统分层架构与运维观测闭环](docs/images/system_architecture.png)

---

## 文档导航总览

| 文档 | 内容摘要 |
| :--- | :--- |
| **[CLI / TUI 现场运维与控制手册](docs/cli_tui_guide.md)** | `tools/scan_slam_ctl.py` 图文详解：宽/窄屏 TUI 双栏卡片、趋势火花图、告警过滤滚动、全部 14 个快捷键、CLI 子命令、热调参白名单与脚本集成 |
| **[分层配置、Launch 启动与部署指南](docs/configuration_and_deployment.md)** | 四层 YAML 叠加体系、`prod` / `rk3399` / `dual_lidar_agv` / `lite` / `pro` / `max` 预设详解、ROS 2 接口速查、硬件准入指标与 ARM 大小核部署 |
| **[离线诊断、标定与 1:1 复现工具链指南](docs/tools_and_diagnostics.md)** | `inspect_recording.py`（`sensor_health` 软硬件归因与自动 Diff）、`inspect_blackbox.py`、`analyze_map_zones.py`、数据集评测与 cgroup v2 配置 |
| **[系统架构与长期维护指南](docs/architecture.md)** | 模块单向依赖边界、多线程锁层级铁律、二进制格式（`SLOCRAW1`/`SLOCBB03`/`.ssmap`）向后兼容约定与 7 路 CI 门禁 |
| **[产线外参标定与出厂验收 SOP](docs/production_calibration_sop.md)** | 45 秒固定激励采集、外参/轮径公差门禁判定与“一机一档”归档流程 |
| **[长走廊退化与对称重定位说明](docs/corridor_relocalization_notes.md)** | 长走廊退化、射线可见性约束与对称重定位的通用泛化 vs 工程优化权衡 |
| **[泛化架构独立审核与演进路线](docs/generalization_audit_and_roadmap.md)** | 泛化架构交叉审核意见、三大工程陷阱与四阶段落地路线 |
| **[更新日志 (CHANGELOG)](CHANGELOG.md)** / **[贡献指南](CONTRIBUTING.md)** | 版本演进记录、C++/Python 代码规范与推送前本地 Lint 流程 |

---

## 一、快速开始：构建、演示与运维控制

### 1.1 构建与测试

```bash
# 方式 A：ROS 2 Jazzy 全量构建与测试（含核心单测、节点集成测试、回归测试与 ament lint）
source /opt/ros/jazzy/setup.bash
colcon build --packages-select scan_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select scan_slam --ctest-args --output-on-failure
colcon test-result --all --test-result-base build/scan_slam --verbose

# 方式 B：独立零 ROS 核心编译与单测（适合快速本地预检与无 ROS 环境）
cmake -S . -B build_core -DSLOC_BUILD_ROS=OFF -DBUILD_TESTING=ON -DSCAN_SLAM_WERROR=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build_core -j"$(nproc)" && ctest --test-dir build_core --output-on-failure
```

### 1.2 端到端仿真演示（无需硬件）

```bash
# 定位仿真演示（40×30m 仓库 104m 环路，含 2% 轮滑与 10 帧人群遮挡）
ros2 launch scan_slam demo.launch.py
# 建图仿真演示
ros2 launch scan_slam mapper_demo.launch.py save_map_path:=/tmp/demo_map

# 另一终端观察
ros2 topic echo /localizer/status          # TRACKING / score / inlier_ratio / fine_mode
ros2 topic echo /localizer/pose            # PoseWithCovarianceStamped (map 系)
ros2 run tf2_ros tf2_echo map odom         # 定位输出 TF
```

### 1.3 真机分层启动与 CLI / TUI 现场控制

节点默认 `autostart: false`（适配 Nav2 `lifecycle_manager`），单机调试传入 `autostart:=true`（详细参数叠加与接口清单见 [分层配置与部署指南](docs/configuration_and_deployment.md)）：

```bash
# 生产定位启动（支持 prod / rk3399 / dual_lidar_agv）
ros2 launch scan_slam localizer.launch.py profile:=prod override_params_file:=/etc/robot/site_override.yaml

# 万平米级建图启动（支持 lite / pro / max，可叠加 mapper_prod.yaml 开启 UDS 控制与持久录制）
ros2 launch scan_slam mapper.launch.py profile:=pro \
  override_params_file:=$(ros2 pkg prefix scan_slam)/share/scan_slam/config/mapper_prod.yaml \
  autostart:=true

# 通过 UDS 控制面（0600 权限）进入零依赖交互式 TUI 仪表盘（无 TTY 自动降级编号菜单）
python3 tools/scan_slam_ctl.py             # 自动探测活跃节点
python3 tools/scan_slam_ctl.py -m          # 直接连接建图节点
python3 tools/scan_slam_ctl.py nodes -P    # 一键巡检本机全部活跃节点
python3 tools/scan_slam_ctl.py -m -P -w status
```

![scan_slam_ctl Mapper TUI 实时仪表盘](docs/images/tui_overview_mapper.png)

更多 TUI 页面截图（Localizer 视图、告警分级过滤、外部进程 `[D]` 态监控、帮助浮窗）、全部快捷键与 CLI 子命令请阅读 **[CLI / TUI 现场运维与控制手册](docs/cli_tui_guide.md)**。

---

## 二、定位算法实验结论（E1–E10）

所有数据来自 [docs/benchmark_results_x86.txt](docs/benchmark_results_x86.txt)（`ros2 run scan_slam scan_slam_benchmark` 可完整复现；快速冒烟加 `--quick`）。仓库仿真 40×30m（800×600 cells，5cm 分辨率），720 束 12m 雷达，MapField 一次性构建耗时 **27.7 ms**。**所有匹配器共用同一张 SDF 似然场地图（σ=0.20m）并在配对试验上评测**。

### E1 跟踪精度（先验误差 ~2cm/0.5°，无噪扫描，100 帧配对）

| 匹配器 | 位置中位误差 | p90 | 航向中位误差 | 耗时 (ms) | 成功率 (<5cm & <1°) |
|---|---|---|---|---|---|
| correlative | 20 mm | 30 mm | 0.092° | 6.36 | 100.0% |
| **field_gn (SDF 场 GN)** | **20 mm** | **29 mm** | **0.047°** | **0.054** | **100.0%** |
| icp_p2p | 20 mm | 31 mm | 0.047° | 0.297 | 100.0% |
| ndt | 35 mm | 35 mm | 0.001° | 0.132 | 99.0% |
| **composed** | **20 mm** | **29 mm** | **0.047°** | 6.39 | **100.0%** |

> 注：在 5cm 栅格地图上，激光射线命中占据格前沿面与占据格中心（SDF=0）存在半胞元（25mm）几何量化差，因此干净扫描的中位位置误差收敛在 ~20mm 物理下界。

### E2 捕获范围（跨匹配器配对试验，大初始误差下的成功率）

| 匹配器 | 0.05m / ±2° | 0.15m / ±5° | 0.40m / ±10° | 0.80m / ±18° | 1.50m / ±30° | 大误差耗时 (ms) |
|---|---|---|---|---|---|---|
| correlative (±0.15m) | 100.0% | 100.0% | 0.0% | 0.0% | 0.0% | 6.0 |
| correlative_wide (±1.6m) | 100.0% | 100.0% | 100.0% | 100.0% | 100.0% | 208.8 |
| field_gn 单独 | 100.0% | 100.0% | 98.0% | 48.0% | 6.0% | 0.2 |
| icp_p2p 单独 | 100.0% | 100.0% | 28.0% | 10.0% | 4.0% | 1.5 |
| ndt 单独 | 100.0% | 68.0% | 0.0% | 0.0% | 0.0% | 0.2 |
| **composed (±0.15m)** | **100.0%** | **100.0%** | **100.0%** | **86.0%** | 16.0% | **6.2** |
| **composed_wide (±1.6m)** | **100.0%** | **100.0%** | **100.0%** | **100.0%** | **100.0%** | 208.8 |

### E3–E5 噪声、动态障碍与长走廊严格退化

| 场景 | correlative | field_gn | icp_p2p | ndt | composed |
|---|---|---|---|---|---|
| E3 测距噪声 σ=0/1/3/5cm（中位误差 mm） | 19/19/15/30 | **20/20/14/14** | — | 35/35/30/26 | **20/20/14/14** |
| E4 动态障碍（每帧实注 2 个近距箱，共 200 箱） | 21mm / 99% | **22mm / 99%** | — | 35mm / 99% | **22mm / 99%** |
| E5 30×3m 走廊退化（沿轴/横向方差 m²） | 0.009 / 0.00019 | **12.482 / 0.00010** | 16.613 / 0.00010 | 0.068 / 0.00073 | **12.482 / 0.00010** |

**各向异性 EKF 走廊行走 4m（2% 轮滑，16/16 帧全采纳）**：横向最大误差 **0.0 mm**（激光锁死侧墙），沿轴最大误差 **79.8 mm**（精确等于 4m × 2% 轮滑，沿不可观测方向自动信任里程计）。

### E6–E10 扫描密度、全局重定位、轨迹架构与 IMU 陀螺融合

| 实验 | 核心结论 | 关键指标 |
|---|---|---|
| **E6/E7 扫描密度与耗时** | `scan_subsample: 2`（360 束）耗时直接减半、精度损失 < 1 mm | `composed` 6.46 ms → **3.31 ms**；`field_gn` 仅 **0.054 ms** |
| **E8 全局重定位（冷启动）** | 滑窗最大值栈 B&B + top-K 多假设完胜粒子滤波 | B&B **76.7% / 20.38 ms** vs 2 万粒子 PF 6.7% / 445.89 ms（快 22×） |
| **E9 104m 环路架构对比** | `LocalizerCore + composed` 最大误差仅为 PF 的 1/7 | 平均 **17.6 mm** / 最大 **31.4 mm** / 100% 采纳 vs PF 33.2 mm / 215.8 mm |
| **E10 4D EKF IMU 融合** | 10% 地毯重打滑仍 97.1% 采纳，在线收敛零偏 `b_g` | 仅轮式发散（6.98 m）→ +IMU 平均 **23.3 mm**（`b_g` 误差 < 0.0003 rad/s） |

### 架构选型总结表

| 组件 | 推荐方案 | 实验依据 |
|---|---|---|
| 精修匹配 | **SDF 连续场 GN**（点-线等价） | E1/E3/E5/E7 全维最优（0.054 ms） |
| 捕获匹配 | **correlative → field_gn (`composed`)** | E2 窗口内 100% 无局部极小 |
| 跟踪架构 | **4D 各向异性 EKF + 四门限状态机** | E5 退化有界、E9 最大误差降为 PF 的 1/7 |
| 全局重定位 | **滑窗最大值栈 B&B + top-K 多假设队列** | E8：20 ms、76.7% 召回，22× 快于 PF |
| 动态抑制 | Huber + 3σ `trim_dist` | E4 实注 200 动态箱保持 99% 成功率 |
| 航向鲁棒性 | 4D EKF 陀螺融合（`use_imu: true`） | E10：10% 重打滑仍 97.1% 采纳且在线估计 `b_g` |
| 对接精修 | `localizer/set_fine_mode` 服务热切换紧配置 | 缩小搜窗/截断并提高内点率门限至 0.75 |

---

## 三、万平米级 2D 激光建图（`scan_mapper`）与硬件梯度配置

`scan_slam` 内置纯 C++20 子图位姿图建图引擎 `scan_mapper`，支持 ≥ 10,000 m² 场景实时建图（详见基准 [docs/mapper_benchmark_results_x86.txt](docs/mapper_benchmark_results_x86.txt)，运行 `ros2 run scan_slam scan_mapper_benchmark` 复现）：

- **粗精分离异步闭环**：高点数扫描在 `AsyncLoopWorker` 粗搜阶段采用空间体素下采样（去除近距重叠冗余、100% 保留远处稀疏结构），捕获后在全量细点云上执行 Field-GN 亚像素精修与 `beam_physics` 物理可见性校验。
- **收尾同步闭环补检与一键拉平**：`wait_async_idle` 在线曾出现异步覆盖丢任务时自动补检闭环；`save_map` 支持按需 `auto_align` 主轴拉平。
- **万平米级内存治理**：1 B/格冻结子图压缩、5 cm 闭环场解耦、关键帧点云毫米级紧凑存储与 `.ssmap` 多会话续建。

| 档位 | 配置文件 | 分辨率 | 激光采样 | 闭环场 LRU 上限 | 适用定位 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Lite** | [config/profiles/lite_mapper.yaml](config/profiles/lite_mapper.yaml) | 5 cm | `scan_subsample: 2` | 16 | 轻量低功耗平台，严格控制 CPU 与内存 |
| **Pro** | [config/profiles/pro_mapper.yaml](config/profiles/pro_mapper.yaml) | 5 cm | `scan_subsample: 1` | 48 | 标准万平米级（≥ 10,000 m²）高精度实时建图 |
| **Max** | [config/profiles/max_mapper.yaml](config/profiles/max_mapper.yaml) | 2.5 cm（闭环场 5 cm） | `scan_subsample: 1` | 64 | 高算力精细建图与对接地图导出 |

---

## 四、真实公开数据集基准与离线 1:1 复现排障

| 公开真实数据集 | 测试重点 | 核心实测结论 |
| :--- | :--- | :--- |
| 浙大玉泉 GP-SLAM-2D（曹光彪 46×46m / 永谦 27×28m） | 5 匹配器对比、异步全局恢复、3×绑架、对称走廊消歧 | 曹光彪默认参数 94.43% / 0.101 m ATE、绑架 3/3；永谦 ATE **4.729 m → 0.725 m (-84.7%)** |
| Cartographer MiR100（24×15m，360 s / 124.5 m） | 4D EKF 在线陀螺零偏估计、50% 打滑、无里程计 | 12 组全 **0 Lost**；`+0.08/+0.25 rad/s` 零偏 11.2/17.7 s 收敛（`<0.03°/s`）；50% 打滑 `kMahal` **-91.0%**；无里程计+陀螺 **99.98%** |
| Cartographer 德意志博物馆双包（53×44m，+22 天） | 跨 22 天环境变化 + 零轮式里程计冷启动压测 | 32.3% 动态变化下 **14.8 s** 冷启动锁定（`score=0.866`），明确 3D 背包俯仰晃动边界 |

### 常用离线体检、黑匣子复盘与 1:1 自动 Diff

```bash
# 1. SLOCRAW1 无损录制完整性校验 + sensor_health 软硬件归因体检
python3 tools/inspect_recording.py /var/log/scan_mapper/recordings/run.slocraw

# 2. SLOCBB03 黑匣子事故包校验、2×2 出图与无损导出 SLOCRAW1
python3 tools/inspect_blackbox.py fault.slocbb --map map.yaml --csv diag.csv --plot diag.png
python3 tools/inspect_blackbox.py fault.slocbb --export-slocraw /tmp/bb.slocraw

# 3. 建图 / 定位离线 1:1 回放 + 新旧算法逐帧自动 Diff
./build_core/scan_mapper_dataset_eval --input /tmp/run.slocraw --sync --algo-csv /tmp/replay_map.csv --map-out /tmp/new_map
python3 tools/inspect_recording.py /tmp/run.slocraw --compare-csv /tmp/replay_map.csv --diff-out /tmp/diff_map.json
```

完整工具链说明（含产线标定、地图退化区分析、cgroup v2 授权与公开数据集门禁）详见 **[离线诊断、标定与 1:1 复现工具链指南](docs/tools_and_diagnostics.md)**。

---

## 五、工程目录结构

```text
scan_slam/
├── include/scan_slam/ & src/
│   ├── common/          SE(2) 代数、MapField、YAML/PGM I/O、ScanFilter、ControlIPC、SLOCRAW1
│   ├── governor/        ResourceGovernor、ProcMonitor、PolicyEngine、CgroupController
│   ├── matching/        Correlative / Field-GN / ICP-P2P / NDT / Composed / B&B / BeamPhysics
│   ├── localizer/       LocalizerCore、LocalizerPipeline、AsyncGlobalWorker、BlackboxRecorder、OnlineCalibMonitor
│   ├── mapper/          MapperCore (前端/闭环/导出 3 TU)、SubmapGrid、PoseGraph2D、AsyncLoopWorker、SessionIO
│   └── ros/             LocalizerNode、MapperNode (ROS 2 Jazzy 生命周期组件节点)、LocalizerSim
├── config/
│   ├── localizer.yaml / localizer_prod.yaml   定位基线与量产安全差量层
│   ├── mapper.yaml / mapper_prod.yaml         建图基线与量产安全差量层
│   └── profiles/                              lite / pro / max 建图、rk3399、dual_lidar_agv、site_override 模板
├── launch/                                    demo / mapper_demo / localizer / mapper 四个启动文件
├── tools/                                     scan_slam_ctl.py (CLI/TUI) 与 10 个诊断/标定/评测/运维脚本
├── test/                                      24+ 组 C++ GTest + 9 组 Python 工具链与配置一致性单测
└── docs/                                      架构、CLI/TUI 图文手册、配置部署、工具链、SOP 与基准归档
```

---

## 六、安全性设计与已知边界

1. **拒绝永远比接受坏匹配便宜**：四道门（得分、内点率、马氏距离 χ²(3)、最小特征值）任一不过即拒绝观测；连续拒绝 → `DEGRADED` → `LOST` 自动触发全局重定位，并配备滑动窗口主动绑架检测。
2. **协方差诚实与时间戳纪律**：1cm/0.2° 物理下限；退化方向由未阻尼 Hessian 如实膨胀，Joseph 形式更新保证半正定对称；`map→odom` TF 对齐扫描时间戳并支持保活。
3. **已知边界**：
   - 2D 激光在 5cm 栅格上的物理精度受限于地图分辨率与半胞元量化（中位 ~2cm）；`set_fine_mode` 聚焦收紧门限与截断抑制外点，不包含额外视觉/反光板融合。
   - 在完全重复对称环境（如无限长同规格货架阵列）中，多假设队列会在运动后自动消歧，极端对称场景建议配合 `/localizer/global_hypotheses` 外部先验。
   - 无 `/odom` 模式下采用常值位置预测（配可选 IMU 航向），要求单帧周期内位移落在 `match_window_lin` 范围内。

---

## 许可

Apache-2.0（与 `package.xml` 及全仓源码头一致）。算法参考并致谢：Olson 2009（correlative）、Cartographer（B&B / PrecomputationGrid 思路）、LaMa（连续似然场定位）、AMCL（粒子滤波基线）。
