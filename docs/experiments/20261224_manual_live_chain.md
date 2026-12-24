# 20261224 手动控制/手动建图接入清水主链路 + 手动→自动切换

状态：completed（第 1 项）
最后验证：2026-12-24

## 背景

旧手动栈（`scripts/handoff/manual.sh` → `run_b0_multiview_survey.py` + `manual_sim.py`）与当前清水主链路
（`run_b0_live_opti_acoustic.py`：SVIn2 + RTAB + echo_omniscan3d + 统一 `stage3_map` + Nav2 盲设）是两套东西。
本次把手动驾驶接入主链路，并打通“手动驾驶 → 自动巡检（Nav2 盲设目标 + 认证深度剖面）”切换。

## 改动

- `stage3/live_opti_acoustic_manual.py`（新）：主链路 pilot 的 manual 参考。
  - 读 `/manual/command`（`[monotonic_s, forward, right, down, yaw]`，>0.4 s 视为过期）；`advance()` 推 target，按
    anchor 限幅 `[-0.6,-0.7,-0.65] ~ [1.95,0.7,0.45]`（同旧手动栈）；每 0.1 s 写 `/manual/state`（pose/axes/target/…）。
  - `/manual/auto` 出现后委托 `live_opti_acoustic_nav_route.reference`（Nav2 路径 + 认证深度剖面），记
    `manual_auto_handover`，state 标 `auto:true`。
  - `TASK_SECONDS` 由 `STAGE3_MANUAL_SECONDS` 覆盖（默认 600）；`RECOVERY_DEADLINE_S = int(TASK)+20`（frozen pilot 补丁要求整数）。
- `stage3/live_opti_acoustic_survey_reference.py`：`STAGE3_LIVE_MANUAL=1` 时选 manual 路由；`configure` 钩子
  （`NAV_REPLAN=1` 走 `route.configure`，manual.configure 内部再 `nav_route.configure`；否则单独 hook）。
- `stage3/run_b0_live_opti_acoustic.py`：新增 `--manual` / `--manual-seconds`；可与 `--blind-goal` 组合；
  manual 启动时清理 `/manual` 残留文件（防旧 `auto` 立即触发切换）；拉起 `manual_bridge`（写 `<run>/detour.npz`）
  与 `manual_view`（`manual_sim.camera()` 写 `/manual/frame.jpg`）；timeout 用 manual `TASK_SECONDS+120`。
- `stage3/manual_live_bridge.py`（新）：订阅 `/stage3/map/octomap_grid` 与 `/stage2/feedback/odometry`，每 0.5 s 写
  `<run>/detour.npz`（`state` 形如 [nx,ny,1]，1=occupied、2=unknown；`body=[x,y,-depth,yaw]`），供 `manual_web` 的 `/map` 渲染。
- `stage3/manual_web.py`：`POST /auto` → 写 `/manual/auto`。
- `stage3/manual_live.js`：启用“自动巡检”按钮 → `POST /auto`；状态栏显示“自动巡检中”。
- `scripts/handoff/manual-web-live.sh`（新）：主链路版 web 桥（bus = `$PWD/.local/manual-live`，run 目录作参数）。
- `.local/run_echo_short_opts.sh`（本地脚本）：挂载 `$PWD/.local/manual-live:/manual`；新增 `B0_RAW_MODE=e|local|discard`
  （默认 e 不变；local 留 WSL 本地供离线直接读；discard 验证型 run 跑完删 raw，免去 3–5 分钟 E 盘搬运）。

## 验证

- `manual_smoke_02`（80 s 纯手动，`B0_RAW_MODE=discard`）：completed、0 tracking_loss、task_finished、stonefish exit 0；
  写 `/manual/command` 后 state 显示 pose/target 前进到 x≈0.19、speed 0.069 m/s。
- `manual_auto_01`（200 s，手动→自动 + 纯实测规划体）：手动 2 s 后写 `/manual/auto` → `manual_auto_handover` →
  Nav2 盲设到 `[7.0,-0.2]` 锁存（深度 2.13）；35/35 次重规划 `depth_profile_3d_certified=true`；completed、0 loss。
- `manual_auto_02`（130 s，Web 桥端到端）：`manual-web-live.sh` 起 web；`/state`、`/frame.jpg`（26 KB）、`/map` 正常；
  `POST /drive [1,0,0,0]` 全部 200 并前进（x 0→0.15）；`POST /auto` 200 → state `auto=true`、target 切 Nav2 路径；
  最终到点锁存 `[7.0,-0.2]` 深度 2.13；replan 62 次 certified（1 次未出剖面）；`manual_bridge` 退出 0、`manual_view` 退出 -2（停容器 SIGINT）。

## 用法

```bash
# 手动 + 自动（手动起，网页点“自动巡检”切 Nav2 盲设目标）
B0_RAW_MODE=discard bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_manual_auto_01 217 \
  --manual --manual-seconds 600 --blind-goal 7.0 0.2 \
  --nav-volume evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01/planning_volume_measured.npz \
  --global-map-backend sonar_graph --water-jerlov 0.10 --rtabmap-memory-thr 0 --rtabmap-time-thr 0
# 另开终端起网页（http://127.0.0.1:18753）
bash scripts/handoff/manual-web-live.sh evidence/phase3/<run>
```

## 已知限制

- `goal_preview.py` 的 `/route`（航线预览）仍依赖旧 detour 的那些字段（`measured/log_odds/frame=...`），未适配 live 地图；`/map` 实时栅格显示可用。
- 手动模式默认不带 `--fls-safety`（需要时显式加）；限幅/指令过期与旧手动栈一致。
- `manual_view` 在容器停止时退出码 -2 是 SIGINT，不是故障。
