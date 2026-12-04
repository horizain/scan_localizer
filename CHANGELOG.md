# Changelog

本项目变更记录遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 风格，版本号遵循语义化版本规范。

## [Unreleased]

### Added
- **在线 IMU 陀螺尺度异常熔断（建图 + 定位双端）**：抽离公共 `sloc::ImuScaleGuard`，在 `MapperCore`（#75）与 `LocalizerCore`（#80）自动检测陀螺比例失配（如 1/4×、2× 或反号），触发故障码并清零零偏与 EKF 交叉协方差，永久回退纯 Odom/激光航向。
- **曼哈顿主墙轴自动拉平与按需导出**：新增 `MapperCore::alignToDominantWallAxis()`（#77），并在 UDS `save_map` 与 `tools/scan_slam_ctl.py`（`save-map --align` / TUI `[a]AlignMap`）支持按需拉平（#83）。
- **旁路控制面交互式 TUI**：升级 `tools/scan_slam_ctl.py` 为双模工具，无参直接进入零依赖 Python `curses` 实时仪表盘（支持 `Overview` / `Faults` / `Sys-Procs`、节点切换与单键操作），无 TTY 自动降级纯文本编号菜单；CLI 支持自动探测 Socket、时间戳默认路径与 `set key=val` 快捷调参（#79）。
- **工程与 CI 质量护栏**：
  - 新增 `test/test_config_consistency.py` 双向校验 YAML 与 C++ `declare_parameter` 一致性，并补齐 `MapperNode` 遗漏的 `global_loop_max_candidates` / `global_loop_max_time_ms` 声明（#84）。
  - 新增多子图长序列 LRU 实测回收与 `VmRSS` 水位 CI 回归门禁（#81）。
  - 新增高信噪比 `.clang-tidy` 配置与独立 `Static Analysis (clang-tidy)` CI 任务（#86）。
  - `CMakeLists.txt` 新增可选 `SCAN_SLAM_WERROR`（CI 启用）；`tools/check_lint.sh` 本地补齐 500 行函数体检查（#84）。
  - 新增 `CHANGELOG.md` 与 `docs/architecture.md`（#87）。

### Changed
- **建图核心编译单元拆分**：将 2,219 行 `src/mapper/mapper_core.cpp` 按职责拆分为 `mapper_core.cpp`（前端与子图）、`mapper_core_loop.cpp`（闭环与 LRU）、`mapper_core_map.cpp`（重投影与导出）（#85）；拆分 `MapperCore::processScanWithDelta()` 与 `LocalizerCore::on_scan()` 远离 500 行 lint 上限（#80, #81）。
- **建图终态重投影质量升级**：`buildGlobalMap(true)` 引入两遍 hit-before-miss、8 m 自由空间射线截断、9.5 m 命中截断、75° 掠射角过滤与 `min_occ_hits = 2`，消除长走廊缺墙与墙后双墙重影（#76, #77）。
- **建图内存与 RK3399 性能调优**：
  - `Keyframe` 采用 `CompactScan`（1 mm `int16_t` 量化，4 B/点，超 32.5 m 自动回退 `float32`），`SubmapGrid` 在 `use_tsdf_matching=false` 与终态重投影时跳过 TSDF 分配（#82）。
  - `config/mapper_prod.yaml` 与 `config/profiles/rk3399.yaml` 调优 `max_cached_loop_fields` 与后台闭环吞吐参数（#78）。

### Fixed
- **冻结子图 `MapField` 强引用泄漏**：新增 `SubmapGrid::releaseCachedMapField()` 并在 `MapperCore::enforceLoopFieldLru()` 驱逐时同步释放，5,723 帧真机回放峰值 RSS 下降 > 30%（#78）。
- **动态去鬼影过度擦墙**：修复 `SubmapGrid` 帧内重复命中/穿透去重与连续命中恢复计数，保留薄墙与泡沫板障碍物（#75）。
- **静态分析性能缺陷**：修复 `hypothesis_tracker.cpp` 循环 `push_back` 未 `reserve` 与 `submap_grid.cpp` 特征分解结果隐式拷贝（#86）。

## [1.0.0] - 2026-12-03

### Added
- 独立 C++20 2D 激光定位与建图核心库（零 ROS 依赖，支持 x86_64 与 ARM64 RK3399 NEON）。
- 4D SE(2)+陀螺零偏 EKF、多假设全局重定位、语义区局部精细补丁与强度特征前端。
- 双活跃交叠子图建图、BEV/强度辅助局部与全局闭环、2D 位姿图优化与 `.ssmap` 会话持久化。
- 进程内 `ResourceGovernor` 主动降载、6 维整机健康与 Top-N 外部进程抓拍、`SLOCRAW1` 无损自动录制（#74）、`SLOCBB03` 自描述黑匣子与 UDS 旁路控制面（#69–#72）。
- 高动态场景建图去鬼影过滤（#73）。
