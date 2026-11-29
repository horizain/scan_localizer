# 产线外参标定与出厂验收 SOP

面向产线质检工位的标准化 4 步闭环流程（区分**装配超差返工**与**公差内软件微调**）。

## 1. 工位准备
- 场地：至少 4m × 4m 有清晰直角墙面/立柱特征的标定区（避免纯长走廊或全玻璃墙）。
- 机器人：轮胎胎压正常、雷达支架紧固、已加载对应标定区地图。

## 2. 固定激励采集（约 45 秒）
- 启动自动标定轨迹脚本，让机器人完成 **1 圈 8 字形 + 原地正反转各 1 圈**（确保线速度、角速度与 `x/y/theta` 外参均有充分激励）。
- 导出同步后的帧间增量 CSV（`odom_dx, odom_dy, odom_dtheta, scan_dx, scan_dy, scan_dtheta`）。

## 3. 自动求解与机械公差门禁判定
```bash
python3 tools/calibrate_extrinsics_and_odom.py \
  --csv /tmp/calib_run.csv \
  --sn AMR-2026-0001 \
  --nominal-x 0.25 --nominal-y 0.0 --nominal-theta 0.0 \
  --output-json /var/log/factory/AMR-2026-0001_calib.json \
  --output-yaml /etc/robot/site_override.yaml
```
- **硬拦截红线（默认）**：
  - 雷达位置偏差 `|Δlaser_xy| > 20 mm` → **FAIL（退回机械工位重装）**
  - 雷达偏航偏差 `|Δlaser_theta| > 1.5°` → **FAIL（退回机械工位重装）**
  - 轮径/轮距比例偏差 `> 3%` → **FAIL（检查轮径配置或编码器）**
  - 有效转向帧 `< 10` → **FAIL（轨迹激励不足，需重跑）**
- 仅在 **PASS** 时自动写出该机专属 `/etc/robot/site_override.yaml`。

## 4. 复验与一机一档归档
- 用 `localizer.launch.py profile:=prod override_params_file:=/etc/robot/site_override.yaml` 启动，运行 `tools/run_acceptance_drill.py --binary <benchmark> --repeat 3 --output-json /var/log/factory/<SN>_accept.json`。
- 将 `<SN>_calib.json` 与 `<SN>_accept.json` 随机身 SN 号归档至 MES/质检库。
