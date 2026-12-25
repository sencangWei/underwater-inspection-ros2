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

## 选点→设目标（20261224 补）

- `manual_live_bridge.py`：修正 `stage3_map` 帧（y = -local NED y）；`body=[x,y,-depth,yaw_map]`、`front=[cos,sin,0,0]`、`origin z=-depth`。
- `manual_web.py`：`/route?x,y,d` 在 live detour（无 `frame` 字段）上调用 `live_route()`：目标在栅格内且自由、从当前 body 到目标的直线采样均 free（忽略 body 0.25 m 内的未知自格）才返回 path；`/auto` 可带 `{"goal":[x_map,y_map]}` → 写 `/manual/goal`。
- `manual_live.js`：点“自动巡检”时若 x/y 输入框有值，把该点作为 goal 一起 POST。
- `live_nav2_replanner.py`：`poll_goal_override()` 监听 `/manual/goal`，变化时记 `nav2_goal_override` 并重设 goal、清空路径重规划；runner 启动时清理 `/manual/goal` 等残留。
- 验证：
  - `manual_auto_03`：`/route?2.0,0.3,2.13` → 31 点 1.75 m；`POST /auto {"goal":[2.0,0.3]}` → `nav2_goal_override [2.0,0.3]`；但该点距主柱排除区仅 0.32 m（Nav2 需 0.55 m）→ 3 次 `nav2_replan_failed points=0` → base fallback，未到达（说明选点须在可通行区）。
  - `manual_auto_04`：`/route?1.5,0.0,2.13` → 27 点 1.53 m；`POST /auto {"goal":[1.5,0.0]}` → `nav2_goal_override` → `nav2_replan_ok 27 pts 1.56 m depth_profile=true certified=true` → pilot `goal_arrival_latched [1.53,-0.03]` ✓（经由一次短暂的 `nav_plan_stop empty_path`/`nav_plan_hold` 后恢复）。

## 已知限制

- `goal_preview.py` 的旧 `/route` 依赖旧 detour 字段（`measured/log_odds/frame=...`）；live 链改用 `manual_web.py` 的 `live_route()` 实时栅格直线预览（只查直线上的 free 格，不是完整避障规划）。
- 手动模式默认不带 `--fls-safety`（需要时显式加）；限幅/指令过期与旧手动栈一致。
- `manual_view` 在容器停止时退出码 -2 是 SIGINT，不是故障。

## 无网页验收（Stonefish GUI + RViz + 相机窗口，2026-12-25 补）

不经过网页，直接在桌面看窗口并用终端键盘驾驶：

```bash
# 在 WSL B0 终端里（交互式终端，脚本末尾直接进入键盘驾驶）
cd ~/underwater-inspection-ros2
bash scripts/handoff/manual-accept.sh                 # 默认 run ..._manual_accept_gui_01，domain 221
# 或：bash scripts/handoff/manual-accept.sh <run_name> <domain> [额外 runner 参数...]
```

- 脚本做的事：`--ipc=shareable` 启动仿真容器（GUI 不跳 swap/flush）→ 等待 live state → 起
  `rov-b0:rviz-humble`（与仿真容器共享 network+IPC 命名空间，`live_tf_relay.py` 把
  `/stage3/live_tf(_static)` 转发到 `/tf(_static)`，起**两个** RViz 窗口：
  `live-accept-cloud.rviz` 点云窗口 + `live-accept-occupancy.rviz` 三维占据栅格窗口）→
  起 `rov-b0:175` 的 `live_camera_view.py`（双目 `B0 stereo (left | right)` 单窗口左右并排）→
  在仿真容器内起 `live_octomap_view.py`（订阅 `/stage3/map/octomap_full` 解码占据体素发 `/b0/octomap_voxels`，
  并把实测规划体占据体素发 `/b0/planning_volume_voxels`）→
  在没有 TTY 或 `B0_ACCEPT_NO_TELEOP=1` 时保持终端等待（`Ctrl+C` 关闭全部容器）。
- 窗口：`Stonefish Simulator`（第三视角 3D 仿真）、
  `live-accept-cloud.rviz`（点云窗口：`stage3_map` 实时融合/光学/声学点云 + 路径 + TF）、
  `live-accept-occupancy.rviz`（三维占据栅格窗口：半透明立方体 `/b0/octomap_markers` 实时 octomap +
  `/b0/planning_volume_markers` 实测规划体 + 路径 + TF）、
  `B0 stereo (left | right)`（左目 | 右目并排）。不显示 Echo FLS 图窗。
- 键盘（`scripts/handoff/live_manual_teleop.py`，直接写 `/manual/command`）：`W/S` 前后、`A/D` 右/左横移、
  `↑/↓` 上浮/下潜、`←/→` 转向、`空格` 全停、`G` 切自动巡检（Nav2 盲设目标）、`Q/Ctrl-C` 退出。
  同一键再按一次释放；限幅与手动范围同前（前 -0.6..+1.95 m、右 ±0.7 m、深 -0.65..+0.45 m）。
- 运行时长：`B0_MANUAL_SECONDS=900 bash scripts/handoff/manual-accept.sh`（默认 600 s）。
- 手动 XY 控制（`live_opti_acoustic_manual.configure` 包装，不改冻结 pilot）：
  - 摇杆非零：按第一版演示 `stage3/manual_sim.py` 的 `direct()` 直接下发机体力
    `Fx=1.35*speed*f`、`Fy=1.15*speed*r`、`Mz=0.16*speed*yaw`（`speed` 默认 8，可由 `/manual/speed` 覆盖）；
  - 摇杆回中：**回中锁存**——摇杆松开瞬间把当前 XY 记为保持点，用与 pilot 相同的位置增益
    （Kp=45 N/m、Kd=40 N/(m/s)，不加积分）把机器人拉回并锁在该点；保持点误差 ≤0.12 m 死区时水平推力为 0
    （防止被常值偏置积分成饱和慢推、被 ZUPT 隐藏），误差 >0.12 m 时推力限幅在 8–35 N（足以越过 ZUPT
    的 0.03 m/s 静止门限让 SVIn2 重新跟踪）；手动阶段位姿取 SVIn2 原始 admitted（绕过 map->odom 修正的
    ~0.1–0.36 m 常值偏置）；`/manual/auto` 切自动后完全回到原 pilot 位置/路径 PID+积分（到点锁存不变）。
  - 深度始终由 pressure 深度环保持；`B0_ZUPT` 保持默认 1（关掉会让静止时 SVIn2 估计漂移数米）。
  - 实测（live_06）：悬停 0.017 m；前进 2.5 s 到位 0.145 m（峰 0.30 m）；松键后主动拉回至 0.145 m
    （保持点 0.152 m，误差 7 mm），速度 0.001 m/s，真值同步回到 +0.2 m 并保持；全程 0 loss、正常结束。
- 点云去杂（2026-12-25）：`live_opti_acoustic_cloud.py` 对声学/全向扫描体素要求**至少被 2 帧命中**
  才发布（单帧噪声/悬浮颗粒点不显示），光学点云做 0.20 m 半径离群点剔除（邻居 <2 的孤立点丢弃）；
  `live_octomap_view.py` 对实时 octomap 体素做同样离群剔除（0.20 m 内邻居 <2 丢弃）。
- Stonefish 旁观窗口：phase-2 主流程默认在环境里设 `STAGE1_CAPTURE_ONLY=1`（只录包不渲染旁观视角）；
  live runner 现在给 stonefish 子进程覆盖 `STAGE1_CAPTURE_ONLY=0`，启动 Stonefish 旁观视角渲染，
  窗口里才有第三视角画面（run.log 不应再出现 `STAGE1_CAPTURE_ONLY: spectator rendering disabled`）。
  同时把 `STAGE1_SPECTATOR_HZ` 降到 5、两个 RViz 窗口 `Frame Rate` 降到 10：全速旁观渲染 + 两个 RViz
  会在 WSLg/d3d12 下偶发把 Stonefish 主循环卡住 >0.5 s，触发 pilot 的 `survey_clock_watchdog`
  （`clock_stale_or_regressed`）。
- WSLg 窗口标题若出现 `[WARN:COPY MODE]`，说明 WSLg 的 GPU 共享内存重定向失效（窗口内容不可见）：
  先在 Windows 终端执行 `wsl --shutdown`，等约 10 s，再启动 WSL 并重跑脚本；正常标题不带该前缀。
- 停止全部：`docker rm -f b0-echo-short b0-live-rviz b0-live-cam`（默认跑完后自动删 `raw`，`B0_KEEP_RAW=1` 保留）。
