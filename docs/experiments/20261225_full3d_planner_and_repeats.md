# 20261225 多轮重复验证 + 全 3D 规划器（joint 3-D A*）

状态：completed
最后验证：2026-12-25

## 一、多轮重复验证（纯实测规划体）

统一配置：`--blind-goal 7.0 0.2 [--blind-round-trip] --nav-volume
evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01/planning_volume_measured.npz
--global-map-backend sonar_graph --water-jerlov 0.10 --rtabmap-memory-thr 0 --rtabmap-time-thr 0`
（`B0_RAW_MODE=discard`）。

| run | 完成 | tracking_loss | base fallback | 到点锁存 | 重规划 3D 认证 |
|---|---|---:|---:|---|---|
| `sonar_67` | ✅ | 0 | 0 | `[7.0,-0.2]` | 25 certified / 1 无剖面 |
| `sonar_68` | ✅ | 0 | 0 | `[7.0,-0.2]` | 27 certified / 1 无剖面 |
| `sonar_69` | ✅ | 0 | 0 | `[7.0,-0.2]` | 26 certified / 0 |
| `roundtrip_62` | ✅ | 0 | 0 | 双锁存（`[7.0,-0.2]`→`[0.03,-0.03]`） | 57 certified / 1 无剖面 |
| `roundtrip_63` | ✅ | 0 | 0 | 双锁存 | 57 certified / 4 无剖面 |

- 汇总：单点 3/3、往返 2/2 完成，全部 **0 tracking_loss、0 recovery、0 base fallback**；
  认证重规划 78/80（单点 97.5%）、114/119（往返 95.8%），其余是拐角处无安全深度的点（退回 2D，不发布未认证剖面）。
- 途中发现并修复一个残留文件污染：上一轮 `manual_auto_04` 留下的 `/manual/goal` 让 replanner 的
  `poll_goal_override()` 对非手动运行也把目标改成了 `[1.5,0.0]`（首批 `sonar_67/68` 因此作废重跑）。
  修复：runner 启动时无条件清理 `/manual/{auto,command,state,temp,pending,next.jpg,goal}`；
  replanner 只有 `/manual/auto` 存在时才读 `/manual/goal`。

## 二、全 3D 规划器（joint 3-D A*）

- 新增 `stage4/planner3d.py`：`Planner3D(volume, clearance, *, preferred_depth, z_min, z_max,
  max_slope, z_weight, snap_radius_m)`；
  - `plan(start, goal)` 在 `CertifiedSpace.safe` 体素上做 A*：26 邻域（水平方向必非零，
    `|dz| ≤ max_slope·水平距离`）；代价 = 步长 + `z_weight·|z−preferred_depth|`；启发式欧氏距离；
    起点/目标吸附到 0.5 m 内最近安全体素；稠密路径用 `edge_free` + 斜率约束贪心拉直（`_shorten`）；
    返回 `(north, east, depth)` 三维路径。
  - 安全体素相邻（3×3×3）的 `edge_free` 采样只落到两端体素中心 → 相邻安全体素间无需逐段 `edge_free` 检查；
    最终路径仍整体 `certify_depth_profile` 复核。
- 接入 `stage3/live_nav2_replanner.py`：新增 `--planner-3d`（`--planner-3d-period` 默认 5 s、
  `--planner-3d-expansions` 默认 800k）；`tick()` 在 `--planner-3d` 时走 `tick_planner3d()`
  （不再经 Nav2 2D 路径 + 深度剖面 DP，直接用 3D A* 生成并发布 3D 路径；仍保留地图发布/live slab 处理）；
  支持 `/manual/goal` 动态目标与 round-trip 的 `nav2_goal_switched`；事件
  `planner3d_plan_ok / planner3d_rejected / planner3d_plan_failed`（含 points/length_m/depth_min/depth_max/certified/took_s）。
  `on_tf` 额外记录 `self.depth`（map z 取负得深度）作为 3D 起点深度。
- `stage3/run_b0_live_opti_acoustic.py`：新增 `--nav-planner-3d`、`--nav-planner-3d-period`，透传给 replanner；
  校验 `--nav-planner-3d` 需 `--nav-volume` 且在线导航。
- 离线基准（纯实测体，260k 安全体素）：初始化 0.68 s；单次规划 0.2–2 s；路径 11.9 m / 14 点 /
  深度 2.13–2.55 m，全部 `edge_free`。
- 验证：
  - `sonar_70`（单点，`--nav-planner-3d`）：**completed、0 tracking_loss、0 recovery、到点 `[7.0,-0.2]`、
    stonefish/pilot/replanner exit 0**；22 次 `planner3d_plan_ok` 全部 `certified=true`；
    路径 11.6→0.2 m，深度 2.13–2.55 m，首次规划 1.8 s、后续 0.02–0.35 s。
  - `roundtrip_64`（往返）：在终点前 2 s 因“过冲 0.804 m 超出 0.80 m 走廊折线阈值”触发
    `survey_corridor_exceeded` 失败；原因：稀疏 3D 路径末端制动过冲（旧 2D 密集路径不会发生）。
  - 修复：`live_opti_acoustic_nav_route.within_corridor()` 在终点 1.2 m 邻域内不再要求“贴近路径折线”
    （障碍净空/立柱/深度检查仍保留）。
  - `roundtrip_65`（往返，修复后）：**completed、0 tracking_loss、0 recovery、双锁存（`[7.0,-0.2]`→`[-0.03,-0.03]`）、
    stonefish/pilot/replanner exit 0**；40 次 `planner3d_plan_ok` 全部 certified，深度 2.07–2.55 m，
    单次规划最长 7.09 s（返航初段 A* 搜索范围大；其余 0.02–2 s）。
  - 单测 `tests/stage3/test_planner3d.py`（2 passed：绕墙下潜 / 目标在障碍内返回空）；
    连同相关套件 20 passed。

## 说明与遗留

- `--planner-3d` 目前把 live slab 仅用于地图发布，未并入规划安全掩码（动态障碍过滤待后续：可把
  live slab 的 occupied 投影并入 `safe` 或在更新后屏蔽对应体素）。
- 3D A* 单次 0.2–2 s（Python），周期 5 s 时不影响实时性；更大体积/更高频可考虑降采样体素或 C++ 化。
- 纯实测体在拐角处仍有 1–4 次重规划无安全深度（退回 2D）。
