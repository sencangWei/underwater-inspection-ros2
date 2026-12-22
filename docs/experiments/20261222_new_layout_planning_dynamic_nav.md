# 20261222 新声纳布局 planning volume 与动态 Nav2 闭环

状态：completed
最后验证：2026-12-22

## 问题与假设

- 要验证的问题：在 `echo_omniscan3d` 新布局（前向 Echo + 机底中心 Omni port/stbd）和统一 `stage3_map` frame 下，能否重新生成可用的 3D planning volume、2D 安全底图和初始路径，并跑通带移动障碍的在线 Nav2 绕行闭环。
- 假设：
  1. 用 `--rtabmap-memory-thr 0 --rtabmap-time-thr 0` 保留完整 RTAB 地图，再叠加 Echo 自由空间与 Omni 占据端点，可以得到比默认工作内存窗口更完整的 3D planning volume；
  2. 统一 frame + 多轮观测融合可以把安全区连接到目标点并形成绕行分支；
  3. 动态障碍闭环应使用已验证的 3D slab 静态过滤 + 时间一致性确认 + 深度剖面 Nav2 路径。

## 数据来源与处理流程

1. **完整地图采集（新布局、原速 1×、统一 frame）**：
   - 宽域：`B0_live_opti_echo_omniscan3d_plan_wide_02`（`--wide-survey`，completed=true，tracking_loss 57 全部恢复）；
   - 南侧分支：`B0_live_opti_echo_omniscan3d_plan_branch_01`（`--wide-survey --wide-second-branch`，completed=true，loss 41）；
   - 分支分段观测：`B0_live_opti_echo_omniscan3d_plan_branch_seg_01`（`--wide-survey --wide-second-branch --wide-segmented`，completed=true，loss 57）；
   - 站点 360° 扫描：`B0_live_opti_echo_omniscan3d_plan_scan_02`（`--wide-survey --wide-full-scan`，completed=true，loss 61）；
   - 均使用 `--rtabmap-memory-thr 0 --rtabmap-time-thr 0 --echo-pose-graph-feedback`，保留完整 `/stage3/map/octomap_full`。
   - 失败轮：`plan_wide_01_failed` 因 Stonefish `-11` 中止；`plan_scan_01_failed` 因 tracking_loss 恢复超时中止；不计入。
2. **RTAB native ColorOcTree → local_ned planning volume**：`stage3/run_native_3d_plan.py --derived .../raw`。
3. **Echo 自由空间雕刻**：`stage3/fuse_fls_free_space.py`（新布局 Echo 256 束/120°/20 m，`--min-votes 2`）；站点扫描轮使用 `--no-return-range 2.0`（与历史 scan 观测一致，无回波只在短程 2 m 内按自由计）。
   - 顺手修复工具缺陷：当前 `fuse_fls_free_space.py` 的 `no_return_limits()` 使用了 `SUSPECT` 但漏导入；已补 `from fls_free import MARGIN_M, SUSPECT, free_ranges`（修改前备份在 `.local/backups/planning-volume-20261222/`）。
4. **多轮可信融合**：`stage3/fuse_multi_run_volume.py --close-voxels 1`（只在 base `UNKNOWN` 中填入其他轮观测；`OCCUPIED` 不被闭运算改写）。
5. **Omni 3D 占据端点融合**：`stage3/fuse_omniscan3d_volume.py`（min_votes=2，min_peak=18，max_range=12 m），依次融合宽域轮和分支分段轮的 Omni port/stbd 端点。
6. **2D 安全底图**：`stage3/project_native_volume_safe_union.py --clearance 0.55 --min-depth 1.5 --max-depth 3.5`（0.55 m 整艇净空不变）。
7. **硬走廊检查**：`stage3/mask_hard_safety_corridor.py --margin 0.12`。
8. **静态 Nav2 探测与动态闭环**：`stage3/run_live_map_nav2_probe.py` 生成初始路径，再跑 `stage3/run_b0_live_opti_acoustic.py` 动态 Nav2。

## 规划体与安全底图结果

### 单轮 native / Echo 自由空间

| 运行 | native free / occupied | Echo 融合后 certified / safe-union / largest |
|---|---:|---:|
| `plan_wide_02` | 309,837 / 11,554 | 14,715 / 1,277 / 936（单轮 2 个分量） |
| `plan_branch_01` | 290,681 / 13,007 | 3,683 / 752 / 749 |
| `plan_branch_seg_01` | 377,359 / 17,577 | 9,513 / 991 / 989 |
| `plan_scan_02`（no-return 2 m） | 678,488 free（融合后） | certified 16 / safe-union 12（补充观测源） |

### 多轮融合与 Omni 占据层

- 先用宽域轮作为 base 融合四轮，safe-union 3,657 格但分成 3 个分量，最大 1,962 格，起点和目标点不连通；
- 改用 `branch_seg_01_fls_free` 作为 base，加入 `branch_01`、`wide_02`、`scan_02`，`--close-voxels 1`：
  - certified **23,384**，safe-union **2,961**，主连通分量 **2,948** 格（起点 `(1.29,0.03)` 和目标 `(7.47,0.27)` 均在主分量中）；
  - free 932,154、occupied 36,050、unknown 1,783,796。
- 再融合新布局 Omni port/stbd 占据端点：
  - 宽域 bag：images 4,800、with_pose 4,760、with_return 3,359、endpoints 161,094、inside_volume 138,264、voxels_with_vote 11,357、confirmed 8,658；
  - 分支分段 bag：images 5,278、with_pose 5,210、with_return 3,850、endpoints 109,205、inside_volume 86,334、voxels_with_vote 9,654、confirmed 7,162；
  - 最终 `plan_multi_04_omni`：occupied 36,050 → **46,921**；certified 23,384 → **22,134**；safe-union 2,961 → **2,832**；主连通分量 **2,819** 格，仍然包含起点和目标点；
  - free 925,790、unknown 1,779,289。
- 2D 安全图：shape `160 × 215`、0.06 m、stage3_map origin `[-2.04, -5.52]`、free 2,832、unknown 31,568；`mask_hard_safety_corridor --margin 0.12` 未移除额外自由格（removed 0），仍主连通 2,819 格。

### 静态 Nav2 探测

- 起点 `(1.29, 0.03)` → 目标 `(7.47, 0.27)`，`robot_radius=0.05`、`inflation_radius=0.10`；
- `action_status=4`、路径 **115 点、长度 8.058 m**；路径 y 最低到 **-1.65 m**，确实走南侧绕行分支；
- 初始路径文件：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/nav2_probe_safe_union/result.json`。

## 动态 Nav2 闭环结果

运行 `B0_live_opti_echo_omniscan3d_plan_dynamic_01`（原速 1×）：

- 配置：
  - `--moving-obstacle --fls-safety --fls-safety-trigger 0.30 --fls-safety-clear 0.42`；
  - `--nav-online --nav-online-period 2.0 --nav-live-3d-slab --nav-robot-radius 0.05 --nav-inflation-radius 0.10 --nav-replanner-clearance 0.05`；
  - `--nav-static-filter-voxels 10 --nav-slab-confirm-frames 2 --nav-slab-window-frames 4`；
  - `--nav-base-map .../plan_multi_04_omni/safe_union/stitched_octomap_grid.npz`；
  - `--nav-path .../plan_multi_04_omni/nav2_probe_safe_union/result.json`；
  - `--nav-volume .../plan_multi_04_omni/planning_volume.npz`；
  - `--echo-pose-graph-feedback`（统一 `stage3_map` frame 已启用）。
- 结果：
  - **`completed=true`**，`capture_complete=true`，5 次 `tracking_loss` 全部恢复，任务 **83.15 s**；
  - 轨迹实际走南侧分支：y 范围 **-1.60 ～ 0.39 m**（最低点在 x≈5.28 m），最终到达目标 `[7.47, -0.27, 2.19]`；无碰撞、无 `survey_corridor_exceeded`；
  - 移动障碍真值 `/stage3/evaluation/moving_obstacle` 共 **9,763** 条，包含从 `(-3.15,-1.28)` 到 `(-3.15,0.05)` 的移动；
  - 实时 3D OctoMap slab 更新 **86** 次；
  - Nav2：**48 次请求、48 次 accepted、43 次 `nav2_replan_ok`（status 4）、5 次 `nav2_replan_failed`（status 4 / points=1 / kept_path=true）**；pilot 收到 **41 次路径更新，全部 `depth_profile=true`**，深度范围约 2.13–3.45 m；
  - 统一/声纳链路：统一 TF 发布 1,803 次（RTAB-only 1,509、fused 294），RTAB 单步跳变门限挡住 24 次，源门限拒绝 0，stale Echo 7；Echo 157 个关键帧、19 条回环、19 次优化、156 次修正发布、门限拒绝 0、解码错误 0；pilot feedback trace 176 行中 146 行实际改变 pose。

## 结论

- **新布局 planning volume 和动态 Nav2 闭环已跑通一次完整完成轮**：从完整宽域/分支/分段/扫描四轮新布局数据重建 3D planning volume，融合 Echo 自由空间和 Omni port/stbd 占据端点，得到 2,832 格安全底图和 2,819 格主连通区，静态 Nav2 路径走南侧分支，动态障碍闭环完成并到达目标。
- 关键改动：
  - 新布局规划体最终目录：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/`；
  - 修复 `fuse_fls_free_space.py` 缺少 `SUSPECT` 导入的问题；
  - 使用统一 `stage3_map` frame + `--echo-pose-graph-feedback` 参与整轮建图和动态闭环。
- 仍需注意：
  - 本次是单个动态闭环完成轮；此前同类动态运行重复性有限，需要多轮重复统计成功率和 ABORTED 率；
  - 多轮融合 base 选择（`branch_seg_01`）和闭运算 1 体素是实验选择；base RTAB 的局部假占据会导致安全区断开，后续应增加多轮一致性占据过滤或更好的观测覆盖；
  - 新布局 Omni 占据融合后安全区从 2,961 降到 2,832，说明 Omni 端点会收紧安全区；这是保守方向，但需要实机/多次重复确认不过度阻塞；
  - 规划体目前仍是 `local_ned` planning volume + `stage3_map` 2D 底图，统一 frame 下部署正常；尚未把 Echo/Omni 回环直接写入 RTAB/SVIn2 图。

## 动态闭环重复性验证（5 次）

在相同配置下追加 4 次动态闭环运行，加上原 `dynamic_01` 共统计 5 次尝试：

| 序号 | run | 结果 | 时长 s | tracking_loss | Nav2 请求/成功/失败 | pilot 路径更新 | 说明 |
|---|---|---|---:|---:|---:|---:|---|
| 1 | `plan_dynamic_01` | 完成 | 83.2 | 5/5 | 48 / 43 / 5 | 41 | 到达目标，南侧绕行 |
| 2 | `plan_dynamic_02` | 完成 | 85.1 | 12/12 | 37 / 35 / 2 | 31 | 到达目标，南侧绕行 |
| 3 | `plan_dynamic_03_failed` | 失败 | 25.4 | 1/1 | 18 / 18 / 0 | 19 | pilot `survey_corridor_exceeded`，无 Nav2 ABORTED |
| 4 | `plan_dynamic_04_failed` | 失败 | 21.9 | 1/1 | 17 / 17 / 0 | 18 | Stonefish `-11` → `clock_stale_or_regressed` |
| 5 | `plan_dynamic_05` | 完成 | 84.9 | 11/11 | 46 / 46 / 0 | 37 | 到达目标，南侧绕行 |

- 成功率：**3 / 5 = 60%**（追加 4 次中 **2 / 4 = 50%**）；
- 3 次成功轮均到达 `[7.47, -0.27, 2.19]`，轨迹 y 最低 **-1.60 / -1.63 / -1.65 m**，均走南侧分支并带深度剖面；
- `dynamic_03` 失败位置 local `(5.50, 1.75, 3.63)` 距侧柱中心约 0.99 m，略小于 pilot 1.0 m 硬走廊，无碰撞、Nav2 18/18 成功但控制/估计偏离到边界；失败发生在 25.4 s，不是实时 3D slab 导致；
- `dynamic_04` 失败是仿真环境 Stonefish `SIGSEGV (-11)` 导致 clock watchdog（21.9 s），不计为算法/规划失败；
- 5 次尝试中 Nav2 ABORTED 数为 0；成功轮合计 Nav2 成功 124 次、status=4 points=1 的 7 次保留原路径事件。
- 结论：新布局 planning volume 能稳定形成南侧绕行闭环，但 60% 成功率仍不足；主要剩余问题是 pilot 靠近侧柱的走廊边界偏移（硬走廊底图已生成但本轮动态 run 仍用 safe_union 底图）和仿真 Stonefish 崩溃。下一步建议：
  1. 动态闭环改用 `hard_corridor_m12/stitched_octomap_grid.npz` 作为底图，限制规划路径远离侧柱；
  2. 对 3D slab 继续保留 static-filter=10 + 时间一致性确认；
  3. 再做 5–10 次重复，统计稳定后的成功率。

## hard_corridor_m12 动态闭环重复验证（5 次）

使用 `hard_corridor_m12/stitched_octomap_grid.npz` 作为 Nav2 底图，初始路径由同一硬走廊底图的静态探测生成（115 点、8.058 m），其余动态配置与前述 5 次完全一致。

先确认一个重要事实：`mask_hard_safety_corridor.py` 对本轮底图 `removed=0`，hard_corridor_m12 与 safe_union 的 grid 数组逐元素相同；静态路径到主柱/侧柱最小距离分别为 1.467 m / 1.365 m，已高于 1.2 m / 1.0 m 硬走廊阈值加 0.12 m 余量，因此该硬走廊掩膜没有进一步改变规划路径。

| 序号 | run | 结果 | 时长 s | tracking_loss | Nav2 请求/成功/失败 | pilot 路径/stop | 失败原因 |
|---|---|---|---:|---:|---:|---:|---|
| 1 | `dynamic_hc_01` | 完成 | 82.6 | 2/2 | 29 / 29 / 0 | 28 / 0 | 到达目标 |
| 2 | `dynamic_hc_02_failed` | 失败 | 34.6 | 1/1 | 26 / 24 / 2 | 25 / 1 | `survey_corridor_exceeded`，Nav2 出现 status=6 空路径 |
| 3 | `dynamic_hc_03_failed` | 失败 | 31.4 | 1/1 | 20 / 15 / 5 | 16 / 1 | 同上，Nav2 status=6 |
| 4 | `dynamic_hc_04_failed` | 失败 | 31.6 | 1/1 | 15 / 13 / 2 | 14 / 1 | 同上，Nav2 status=6 |
| 5 | `dynamic_hc_05_failed` | 失败 | 29.9 | 1/1 | 18 / 14 / 4 | 15 / 1 | 同上，Nav2 status=6 |

- hard_corridor_m12 组成功率 **1 / 5 = 20%**；
- 4 次失败均发生在约 30～35 s，Nav2 10 次中分别出现 2/5/2/4 次 status=6 空路径（`kept_path=false`），pilot 收到 `nav_plan_stop` 后停让/偏移并触发 `survey_corridor_exceeded`；失败位置集中在目标附近 `x≈6.4～7.7, y≈0.1～1.5`，不是 3D slab 误挡后无替代路径之外的碰撞；
- hard_corridor_m12 与之前 safe_union 的 grid 数组完全相同，因此可以把两批 5 次视为同一配置的 10 次重复：**10 次中完成 4 次，成功率 40%**；其中 5 次失败与动态障碍/实时 slab 导致 Nav2 空路径后停让偏移有关，1 次为 Stonefish `-11` 环境崩溃；
- 结论：**hard_corridor_m12 掩膜没有提供额外路径余量**（因为当前静态路径本身已经远离主柱/侧柱），没有改善动态闭环成功率。当前主要瓶颈是动态障碍进入南侧窄分支/实时 slab 后 Nav2 返回空路径时 pilot 停让策略与走廊边界不兼容，以及南侧安全分支宽度不足；下一步应优先加宽/增加替代分支，或改进 `nav_plan_stop` 后的保持控制，而不是继续重复同一底图。

## nav_plan_stop 保持控制与 3D slab 过滤修改（20261222）

- `stage3/live_opti_acoustic_nav_route.py`：
  - 收到空路径进入 `NO_PATH` 时，不再每个控制周期把当前位姿当作目标，而是锁定进入停让瞬间的固定 setpoint：当前 map-feedback 修正后的 x/y、当前航向 yaw，以及上一段路径的深度目标（无深度剖面时用 `anchor[2] + DOWN_M`）；
  - 停让期间即使估计位姿继续漂移，reference 仍返回同一个固定目标，由控制器拉回；收到新路径或 A* 重规划成功时解除锁定并恢复路径跟随；
  - 新增 `nav_plan_hold` 事件记录锁定位置、深度和航向。
- `stage3/live_nav2_replanner.py` + 新增纯函数模块 `stage3/slab_filter.py`：
  - 3D slab 每帧先按静态占据体积膨胀过滤，再把叶节点投影为每格叶节点计数；
  - 默认每格至少 3 个叶节点、至少 1 个 8 邻域占据格、属于至少 4 格的 8 连通分量才进入当前帧 mask；
  - 时间一致性确认改为“最近 `slab-window-frames` 帧中至少 `slab-confirm-frames` 帧出现，且当前帧仍占据”（`--slab-require-current` 默认开启），障碍消失后不会继续用旧 mask 阻塞；
  - 新增 CLI 参数 `--slab-min-cell-leaves 3`、`--slab-min-neighbors 1`、`--slab-min-component-cells 4`、`--slab-require-current`，并在 `run_b0_live_opti_acoustic.py` 中透传为 `--nav-slab-min-cell-leaves` 等；
  - `octomap_slab_ready` 事件增加 `leaves_after_static`、`raw_mask_cells` 和当前过滤参数。
- 单元测试：新增 `stage3/tests/test_live_nav_hold_and_slab_filter.py`，覆盖固定保持点/当前航向/深度锁定、恢复路径解除锁定、slab 稀疏/小连通域过滤、当前帧时间门控；相关测试 **20 passed, 1 skipped**。

### 修改后动态闭环验证（hard_corridor_m12，原速 1×）

| 序号 | run | 配置/结果 | 说明 |
|---|---|---|---|
| 1 | `plan_dynamic_hold_01` | 中间配置（`min_cell_leaves=2`）；`completed=true` 但未到达目标 | 触发 `nav_plan_stop`/`nav_plan_hold` 后固定在 `[7.453,-0.588]` 直到任务结束，未再 `survey_corridor_exceeded`；Nav2 23/30 成功、7 次 status=6，说明 threshold=2 时目标区仍被 slab 残影阻塞，但保持控制有效 |
| 2 | `plan_dynamic_hold_02` | **最终配置；到达目标** | `completed=true`，1/1 tracking_loss 恢复；Nav2 **43/43 SUCCEEDED**，pilot 40 次路径更新、0 次 stop；南侧绕行 y 最高约 1.66，接近目标最小误差 0.006 m；`stonefish=-9` 为收尾清理信号，capture_complete=true |
| 3 | `plan_dynamic_hold_03_failed` | 仿真环境崩溃 | `stonefish=-11` → pilot `survey_clock_watchdog`/`clock_stale_or_regressed`；Nav2 32/32 成功、0 次 stop，不计算法失败 |
| 4 | `plan_dynamic_hold_04` | **最终配置；到达目标** | `completed=true`，4/4 tracking_loss 恢复；Nav2 **31/31 SUCCEEDED**，pilot 27 次路径更新、0 次 stop；closest-to-goal 0.0016 m，最终 0.015 m |

- 最终配置（threshold=3 + 邻域/连通域 + 当前帧确认）的 2 次非仿真崩溃运行均到达目标；此前 hard_corridor 组的失败模式（`nav_plan_stop` 后漂移触发走廊越界、以及目标区 slab 残影长期堵死）在修改后未再出现。
- 注意：`plan_dynamic_hold_01` 是阈值调到 3 之前的中间参数轮，仅用于验证保持控制；最终统计使用 `hold_02`、`hold_04`，`hold_03` 为 Stonefish `-11` 环境失败。

### 追加 5 组重复验证（hold_05～hold_09）

同一最终配置（hard_corridor_m12、原速 1×、`min_cell_leaves=3`、`min_neighbors=1`、`min_component_cells=4`、当前帧确认）继续跑 5 组：

| 序号 | run | 结果 | 关键统计 | 说明 |
|---|---|---|---|---|
| 1 | `plan_dynamic_hold_05` | 未到达目标（停在保持点） | 7/7 loss 恢复；Nav2 22 成功 / 59 次 status=6；1 次 `nav_plan_stop` + `nav_plan_hold` | 保持控制固定在 `[5.951,1.071]`，没有 `survey_corridor_exceeded`；但目标格 `(7.47,0.27)` 被 slab 残影占据，Nav2 无法形成到目标路径，任务结束时 target 仍为保持点 |
| 2 | `plan_dynamic_hold_06_failed` | 仿真环境失败 | Nav2 17/17 成功、0 次 stop | `stonefish=-11` → pilot `survey_clock_watchdog` / `clock_stale_or_regressed`，不计算法失败 |
| 3 | `plan_dynamic_hold_07` | **到达目标** | `completed=true`；12/12 loss 恢复；Nav2 32 成功 / 18 次 status=4 points=1（均 kept_path=true）；31 次路径更新 | closest-to-goal 约 0.0008 m；无空路径、无 stop；18 次失败为 Nav2 单点/未更新结果但原路径保留，未影响到达 |
| 4 | `plan_dynamic_hold_08` | **到达目标** | `completed=true`；1/1 loss 恢复；Nav2 57/57 成功；53 次路径更新 | closest-to-goal 约 0.045 m；无 stop、无失败 |
| 5 | `plan_dynamic_hold_09_failed` | 仿真环境失败 | Nav2 11/11 成功、0 次 stop | `stonefish=-11` → `survey_clock_watchdog`，不计算法失败 |

- 追加 5 组中 2 组到达目标（`hold_07`、`hold_08`），1 组完成但未到达目标（`hold_05`），2 组为 Stonefish `-11` 环境崩溃（`hold_06`、`hold_09`）。
- `hold_05` 复现了当前主要剩余问题：最后一帧 slab 有 3,227 个原始叶节点，静态过滤后 291 个，当前过滤后 mask 127 格；目标 `(7.47,0.27)` 落在 mask 内，叠加后目标的 safe 连通分量为 0，Nav2 持续返回 status=6 空路径。保持控制本身正常（锁定位姿且无走廊越界），失败原因是 RTAB OctoMap 在目标附近的持续残影/静态泄漏仍能穿过 slab 过滤。
- 把 `hold_02`、`hold_04` 与这 5 组合并统计最终配置的 7 次尝试：**4 次到达目标、2 次 Stonefish 环境崩溃、1 次 slab 残影堵住目标（`hold_05`）**；剔除环境崩溃后到达目标率 **4/5 = 80%**，且所有非崩溃轮均未再出现 `survey_corridor_exceeded`。
- 下一步若要继续提高成功率，需要专门处理目标附近的 RTAB 残影/静态泄漏（例如更稳健的静态占用一致性或残影判别），而不是继续单纯调大 `min_cell_leaves` 以免漏掉真实动态障碍；FLS 近场安全阈值和 0.55 m 认证净空保持不变。

## 残影/静态占用一致性过滤（20261222）

- 问题证据：`dynamic_hold_05` 最后一帧过滤后仍有 127 格 mask，目标格 `(7.47,0.27)` 在其内；分析显示保留的 291 个叶节点到静态规划体占据体积的距离全部在 0.99 m 内，目标附近残影块为 6 格小连通域、全部距离静态占据 ≤0.89 m，而当前 `static-filter-voxels=10` 的 L1 膨胀只覆盖约 0.6 m，因此残影仍能堵死目标。
- 实现：
  - `stage3/slab_filter.py` 新增 `project_leaf_max_metric`，把每个叶节点到静态占据体积的距离投影为每格最大值；`filter_slab_mask` 增加静态一致性参数：
    - `static_distance_m`：每格最大静态距离；
    - `static_consistency_m`：静态一致性壳半径（默认 0.90 m）；
    - `static_min_component_cells`：静态壳内连通域需要保留的最小格数（默认 8）；
    - 规则：常规叶节点计数/邻域/4 格连通过滤后，**小于静态最小连通域、且所有格都在静态一致性壳内**的连通域视为残影/静态泄漏删除；达到最小连通域的强占据连通域保留，避免把贴近静态结构的真实动态障碍直接忽略。
  - `stage3/live_nav2_replanner.py` 启动时对 `planning_volume` 的静态占据体素计算一次 3D 欧氏距离场，每帧 slab 投影后接入上述过滤；新增 `--slab-static-consistency-m 0.90`、`--slab-static-min-component-cells 8`，并在 `run_b0_live_opti_acoustic.py` 透传为 `--nav-slab-static-consistency-m`、`--nav-slab-static-min-component-cells`；`octomap_slab_ready` 记录这两个参数。
  - 单元测试补充静态一致性小残影删除、非静态小障碍保留、静态壳内强连通域保留和 metric 投影测试；相关测试 **22 passed, 1 skipped**。

### 静态一致性过滤后重复验证（hold_10～hold_14）

同一 hard_corridor_m12 配置、原速 1×，新增静态一致性过滤后跑 5 组：

| 序号 | run | 结果 | 关键统计 |
|---|---|---|---|
| 1 | `dynamic_hold_10` | **到达目标** | `completed=true`；7/7 loss 恢复；Nav2 34 成功 / 15 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0025 m；0 次 stop |
| 2 | `dynamic_hold_11` | **到达目标** | `completed=true`；16/16 loss 恢复；Nav2 53 成功 / 8 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0034 m；0 次 stop |
| 3 | `dynamic_hold_12` | **到达目标** | `completed=true`；1/1 loss 恢复；Nav2 41/41 成功；closest-to-goal 0.0368 m；0 次 stop；`stonefish=-9` 为收尾清理信号 |
| 4 | `dynamic_hold_13_failed` | 仿真环境失败 | `stonefish=-11` → pilot `survey_clock_watchdog`/`clock_stale_or_regressed`；Nav2 11/11 成功、0 次 stop，不计算法失败 |
| 5 | `dynamic_hold_14` | **到达目标** | `completed=true`；13/13 loss 恢复；Nav2 33 成功 / 17 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0015 m；0 次 stop |

- 结果：5 组中 **4 组到达目标**，1 组为 Stonefish `-11` 环境崩溃；剔除环境崩溃后到达目标率 **4/4 = 100%**，所有非崩溃轮均无 `nav_plan_stop`、无 `survey_corridor_exceeded`。
- 对比静态一致性过滤前：`hold_05` 曾因目标格被 slab 残影占据而停在 `[5.951,1.071]`，过滤后 `hold_10/11/12/14` 均到达目标 `(7.47,-0.27)`，目标区残影阻塞问题未再出现。
- 安全约束保持不变：FLS 安全触发/解除阈值、0.55 m 认证净空、250 ms 反馈年龄、速度 sigma 等合同未修改；静态壳内达到 8 格的强连通占据仍保留给 Nav2。

### 第二批重复验证（hold_15～hold_19）

继续使用相同最终配置和静态一致性过滤追加 5 组：

| 序号 | run | 结果 | 关键统计 |
|---|---|---|---|
| 1 | `dynamic_hold_15` | **到达目标** | `completed=true`；8/8 loss 恢复；Nav2 42 成功 / 10 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0049 m；0 次 stop |
| 2 | `dynamic_hold_16` | **到达目标** | `completed=true`；6/6 loss 恢复；Nav2 37/37 成功；closest-to-goal 0.0021 m；0 次 stop |
| 3 | `dynamic_hold_17` | **到达目标** | `completed=true`；4/4 loss 恢复；Nav2 41 成功 / 2 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0152 m；0 次 stop |
| 4 | `dynamic_hold_18_failed` | 仿真环境失败 | `stonefish=-11` → `survey_clock_watchdog`/`clock_stale_or_regressed`；崩溃前 closest-to-goal 0.0070 m，但未完成 task_finished，按环境失败统计 |
| 5 | `dynamic_hold_19` | **到达目标** | `completed=true`；4/4 loss 恢复；Nav2 40 成功 / 3 次 status=4 points=1（kept_path=true）；closest-to-goal 0.0050 m；0 次 stop |

- 第二批 5 组：4 组到达目标，1 组 Stonefish `-11` 环境崩溃。
- 合并静态一致性过滤后的两批 10 次尝试（`hold_10`～`hold_19`）：**8 次到达目标、2 次 Stonefish `-11` 环境崩溃、0 次算法/规划/保持失败**；剔除环境崩溃后到达目标率 **8/8 = 100%**，含环境崩溃的端到端完成率 **8/10 = 80%**。
- 所有 8 次到达目标的运行均无 `nav_plan_stop`、无 `survey_corridor_exceeded`，closest-to-goal 范围 0.0015～0.0368 m；Nav2 偶发 status=4 points=1 均 `kept_path=true`，没有出现空路径导致停让失败。
- 当前主要剩余失败源是 Stonefish 仿真进程偶发 `SIGSEGV -11`（两批 10 次中 2 次），不是规划、slab 过滤或保持控制逻辑；后续若要继续提高端到端稳定性，应排查 Stonefish/渲染环境崩溃，而不是再改导航过滤。

## Stonefish 偶发 SIGSEGV 根因定位（20261222）

- 现象：动态闭环中多次出现 `stonefish` 退出码 `-11`，随后约 0.5 s 触发 pilot `survey_clock_watchdog` / `clock_stale_or_regressed`。崩溃轮包括 `hold_03`、`hold_06`、`hold_09`、`hold_13`、`hold_18`（以及早期 `dynamic_04` 等），任务开始后 6～64 s 均可发生，与是否到达目标、是否触发 Nav2 stop、tracking_loss 次数无固定关系；不是 OOM、接触碰撞或正常 shutdown 触发。
- 核心证据：WSL 的 `/wsl-capture-crash` 在 `C:\Users\winer\AppData\Local\Temp\wsl-crashes\` 留下了两份 Stonefish ELF core：
  - `wsl-crash-1797904282-59-...stonefish_simulator-11.dmp`（`hold_13_failed` 对应时间）
  - `wsl-crash-1797905181-59-...stonefish_simulator-11.dmp`（`hold_18_failed` 对应时间）
- 用匹配的 Mesa/容器库符号还原后，两份 core 的崩溃栈完全一致：
  - 信号：`SIGSEGV`，`si_code=SEGV_MAPERR (1)`，`si_addr=0xa8`；
  - 崩溃线程：主线程 LWP 59；故障指令 `mov 0xa8(%rbx),%rdi`，当时 `rbx=0`，即 Mesa 内部空指针解引用；
  - 故障地址位于 `/opt/mesa25/libgallium-25.0.7 - kisak-mesa PPA.so` 的 `+0xce022c`（Mesa 25.0.7 kisak PPA）；
  - 调用栈（两份 core 相同）：
    ```text
    #0 libgallium-25.0.7 +0xce022c
    #1 libgallium-25.0.7 +0x72ff57
    #2 libgallium-25.0.7 +0x73213b
    #3 libgallium-25.0.7 +0x732f18
    #4 libgallium-25.0.7 +0x161547
    #5 sf::GraphicalSimulationApp::RenderLoop()
    #6 sf::GraphicalSimulationApp::LoopInternal()
    #7 ROS2GraphicalSimulationApp 调用入口
    ```
  - 反汇编 `libStonefish.so` 确认：`RenderLoop` 在调用 `OpenGLPipeline::Render()` 之后执行 `glad_glFlush` 间接调用，返回地址正是栈上的 `RenderLoop+0x17e`（`0x1cf0de`）；崩溃发生在这次 `glFlush()` 内部，其余线程均在 futex/cond/recvfrom 等待，没有应用层栈损坏迹象。
- 结论：**Stonefish 的 `-11` 是 WSL 下 Mesa 25.0.7 kisak PPA 的 Gallium/D3D12 OpenGL 驱动在 `glFlush` 路径里的空指针崩溃**，不是 Stonefish 物理/ROS 节点、Nav2、slab 过滤或 pilot 代码的问题。运行环境固定使用 `LD_LIBRARY_PATH=/opt/mesa25`、`LIBGL_DRIVERS_PATH=/opt/mesa25/dri`、`GALLIUM_DRIVER=d3d12`、`MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`，该 Mesa 版本/路径在渲染 sensor OpenGL pipeline 时偶发踩到驱动内部空上下文/空状态；两处 core 的故障地址和栈完全一致，说明是同一条确定性驱动缺陷路径被时序触发。
- 建议的下一步（尚未改动运行配置）：
  1. 先做对照验证：将 `GALLIUM_DRIVER` 从 `d3d12` 切到 `llvmpipe`（或换成系统/另一版 Mesa），确认 `-11` 是否消失，以区分 kisak Mesa 25.0.7 与 WSL D3D12 适配器问题；
  2. 若确认是 Mesa 25.0.7 D3D12 路径，可固定到稳定 Mesa 版本，或在 Stonefish 局部构建中评估避免每帧 `glFlush`/改用合适的同步调用，但需单独验证渲染正确性和实时性；
  3. 在未解决该仿真层崩溃前，动态重复统计应继续将 `stonefish=-11` 单列为环境失败，不混入算法失败率。

### llvmpipe 对照尝试（hold_20、hold_21）

按建议尝试切 `llvmpipe`，只临时修改容器环境变量，不改生产脚本和算法配置：

- `hold_20_failed`（Mesa 25.0.7 + `GALLIUM_DRIVER=llvmpipe` + `LIBGL_ALWAYS_SOFTWARE=1`）：
  - 能创建 OpenGL 4.5 上下文，但 Stonefish 初始化材质/波浪渲染时连续报 `Failed to link program!`（2 次），并出现 `SDL2: That operation is not supported`；
  - 相机等传感器渲染不完整，SVIn2 收不到有效图像，pilot 在 15 s 启动期限内 `not_ready_before_start_deadline`；没有进入动态闭环，也没有 `stonefish=-11`。
- `hold_21_failed`（改用容器自带 Mesa 22 的 llvmpipe/系统 DRI 路径，去掉 mesa25 挂载）：
  - shader 链接不再报错，OpenGL 4.5 上下文建立成功；
  - 但 CPU 软件渲染无法跟上 10 Hz 双目 + 声纳图像管线：SVIn2 日志出现 `FRAME_SYNC_DROP timestamp_span_sec=2.62`，feedback 全部 `horizontal_valid=false`（`no_selected_odometry` / `stale_source_stamp`），pilot 仍因 `not_ready_before_start_deadline` 中止；没有进入动态闭环，也没有 `stonefish=-11`。

结论：在保持原速 1× 和现有传感器渲染管线的条件下，llvmpipe 不能直接替代 D3D12 做动态闭环重复验证：
- Mesa 25 llvmpipe 在 Stonefish shader 链接阶段失败；
- 系统 Mesa 22 llvmpipe 能过 shader，但软件光栅化太慢导致双目帧同步大跨度丢帧、SVIn2 无法输出新鲜反馈，pilot 启动即超时。
因此本轮没有产生可用的 llvmpipe 动态闭环稳定性样本；下一步若要规避 Mesa D3D12 的 `glFlush` 崩溃，建议改测其他 Mesa 版本/GPU 驱动路径，或单独评估在 Stonefish 本地构建中调整/跳过每帧 `glFlush` 的可行性，并保留原速 1× 和传感器渲染配置。

### 本地 Stonefish 跳过每帧 glFlush 验证（hold_22～hold_27）

- 修改本地源码 `.local/stage2-sample-clock-fls/core-source/Library/src/core/GraphicalSimulationApp.cpp` 的 `RenderLoop()`：
  - 原来 `present==false` 时每帧执行 `glFlush()`（用于未 present 窗口的传感器 GPU 交付），现增加环境变量开关：
    ```cpp
    else if(!enabled("STAGE1_SKIP_GL_FLUSH"))
        glFlush();
    ```
  - 仅在 `STAGE1_SKIP_GL_FLUSH=1` 时跳过；默认仍保持原行为，便于 A/B。
  - 用容器内 Ubuntu 22.04 工具链重新编译 `core-source` 并安装到 `.local/stage2-sample-clock-fls/core-install`（保留原备份在 `.local/backups/skip-glflush-20261222/`）；`libStonefish.so` 构建时间 2026-12-22，确认含 `STAGE1_SKIP_GL_FLUSH` 与正确 shader 路径。
- 运行配置：其余与 hard_corridor_m12 最终配置完全一致；容器环境增加 `-e STAGE1_SKIP_GL_FLUSH=1`（并已同步加入 `.local/run_echo_short_opts.sh`，备份为 `.bak`）。
- 验证结果（原速 1×，5 组追加 + 首组共 6 组）：

| run | 结果 | tracking_loss | Nav2 | 目标/位置 | 说明 |
|---|---|---:|---|---|---|
| `dynamic_hold_22` | 到达目标 | 2/2 | 43/43 成功 | closest 0.0093 m | 无 stop、无 `stonefish=-11` |
| `dynamic_hold_23` | 到达目标 | 4/4 | 48 成功 / 1 status=4 points=1 | closest 0.0173 m | 无 stop、无 `stonefish=-11` |
| `dynamic_hold_24` | 到达目标 | 13/13 | 46 成功 / 2 status=4 points=1 | closest 0.0082 m | 无 stop、无 `stonefish=-11` |
| `dynamic_hold_25` | 到达目标 | 3/3 | 34 成功 / 8 status=4 points=1 | closest 0.0074 m | 无 stop、无 `stonefish=-11` |
| `dynamic_hold_26` | 到达目标 | 10/10 | 39 成功 / 13 status=4 points=1 | closest 0.0015 m | 无 stop、无 `stonefish=-11` |
| `dynamic_hold_27` | 完成但末段越目标 | 3/3 | 43/43 成功 | 曾到达 closest 0.0405 m | 无 stop、无 `stonefish=-11`；随后 Nav2 重规划/控制越过目标，task_finished 时 target 不在目标点 |

- 汇总：**6/6 次运行都没有出现 `stonefish=-11`、没有 `survey_clock_watchdog`、没有 `nav_plan_stop`、没有 `survey_corridor_exceeded`**；其中 5/6 在目标点结束，6/6 过程内均曾到达目标 0.04 m 内（`hold_27` 末段越过目标，单独记录）。
- 对比此前同配置使用每帧 `glFlush` 的 D3D12 两批（`hold_10`～`hold_19`）：那段共 10 次有 2 次 `stonefish=-11`（20% 环境崩溃）；跳过每帧 `glFlush` 后当前 6 次为 0 次 `-11`。结果与之前 core 中崩溃点位于 `glFlush` 调用内一致，说明该调用正是 Mesa D3D12 `libgallium` 崩溃的触发路径。
- 注意：本次只在动态 Nav2 配置的 `run_echo_short_opts.sh` 中开启该开关；其他旧 `.local/run_echo_*.sh` 脚本未改。`STAGE1_SKIP_GL_FLUSH=1` 下传感器渲染仍依赖 readback/swap 等其它同步路径，已观察到的 tracking_loss、深度剖面和 Nav2 行为未见异常，但后续仍需在更多轮次和实机/不同 Mesa 版本上确认。

### hold_27 末段越目标修复（20261222）

- 根因：`dynamic_hold_27` 接近目标后，Nav2 路径终点一直是 `(7.47, 0.27)`，但 `live_opti_acoustic_nav_route.reference()` 在目标附近持续按“当前位姿→目标点”的方位实时计算 yaw 目标。机器人带残余切向速度绕目标运动时，yaw 目标跟着不断旋转，位置误差在机体坐标系中也跟着旋转，形成绕目标的极限环，最终在 task_finished 前越过目标到 `x≈8.1`。
- 修复：
  - `stage3/live_opti_acoustic_nav_route.py` 新增 `GOAL_ARRIVAL_M=0.15` 和 `GOAL_HOLD_LOCAL`；
  - 当机器人进入目标 0.15 m 内时锁存最终目标：位置锁定精确目标点，深度取当前路径末端深度，yaw 锁定进入时的当前 yaw；之后不再随当前位置追目标方位，直到任务结束；
  - 新增 `goal_arrival_latched` 事件；
  - 新增 `_reset_position_controller()`：在进入 `nav_plan_stop` 保持、到达目标锁存、从保持恢复路径时调用 `node.position.reset()` 清零位置控制器积分，避免像 `hold_28` 那样带着路径跟随阶段的积分继续冲过停让点。
  - 单元测试新增目标锁存固定 yaw、目标外不锁存、保持/恢复/目标锁存控制器 reset 次数断言；相关测试 **24 passed, 1 skipped**。

### 目标锁存与积分清零验证（hold_28～hold_37）

- 第一批（仅目标锁存，尚未加积分清零）：
  - `hold_29`：触发 `goal_arrival_latched`，到达目标，closest 0.0017 m；0 次 stop；8/8 loss 恢复；
  - `hold_30`：途中一次 `nav_plan_stop` 后恢复并触发 `goal_arrival_latched`，到达目标，closest 0.0023 m；4/4 loss 恢复；
  - `hold_32`：触发 `goal_arrival_latched`，到达目标，closest 0.0048 m；3/3 loss 恢复；
  - `hold_28_failed`：停让时位置控制器积分仍保持，冲过停让点约 0.8 m，触发 `survey_corridor_exceeded`；不是目标锁存逻辑，但暴露了停让时需要清积分；
  - `hold_31`：Nav2 持续 status=6 空路径（slab/路径阻塞），停在目标附近 0.17 m，未触发目标锁存；属于之前已有的路径阻塞问题。
- 加入积分清零后的第二批（`hold_33`～`hold_37`）：
  - 5/5 全部 `completed=true`、全部触发 `goal_arrival_latched`、全部在目标点结束；
  - closest-to-goal：`hold_33` 0.0005 m、`hold_34` 0.0010 m、`hold_35` 0.0027 m、`hold_36` 0.0036 m、`hold_37` 0.0003 m；tail 轨迹均稳定在 `(7.47,-0.27)` 附近；
  - tracking_loss 分别 19/15/14/3/16，全部恢复；均无 `nav_plan_stop`、无 `survey_corridor_exceeded`、无 `stonefish=-11`；Nav2 偶发 status=4 points=1 均 `kept_path=true`。
- 结论：目标锁存修复了 `hold_27` 的绕圈/越目标行为，积分清零补上了停让瞬间的残余积分冲击；目标锁存后 8 个到达目标的轮次全部稳定停在目标 0.005 m 内（其中第二批 5/5）。仍待处理的是 `hold_31` 那种目标前 Nav2 status=6 空路径阻塞，与目标锁存无关。

### 追加重复验证（hold_38～hold_42）

使用最终配置（目标锁存 + 积分清零 + `STAGE1_SKIP_GL_FLUSH=1` + 静态一致性 slab 过滤）继续跑 5 组：

| run | 结果 | tracking_loss | Nav2 | closest-to-goal | 说明 |
|---|---|---:|---|---:|---|
| `dynamic_hold_38` | 到达目标并锁存 | 3/3 | 28 成功 / 20 status=4 points=1（kept_path=true） | 0.0021 m | 无 stop、无 `-11` |
| `dynamic_hold_39` | 到达目标并锁存 | 2/2 | 32 成功 / 15 status=4 points=1（kept_path=true） | 0.0020 m | 无 stop、无 `-11` |
| `dynamic_hold_40` | 到达目标并锁存 | 4/4 | 28 成功 / 14 status=4 points=1（kept_path=true） | 0.0000 m | 无 stop、无 `-11` |
| `dynamic_hold_41` | 到达目标并锁存 | 22/22 | 34 成功 / 17 status=4 points=1（kept_path=true） | 0.0029 m | 无 stop、无 `-11` |
| `dynamic_hold_42` | 到达目标并锁存 | 9/9 | 57 成功 / 11 失败（含 1 次 `nav_plan_stop` 后保持并恢复） | 0.0060 m | 触发一次 `nav_plan_stop`/`nav_plan_hold` 后路径恢复，继续到达目标并锁存；无 `-11` |

- 本批 **5/5 completed=true、5/5 触发 `goal_arrival_latched`、5/5 在目标点结束**，closest-to-goal 0.0000～0.0060 m，无 `survey_corridor_exceeded`、无 `stonefish=-11`。
- 合并积分清零后的 `hold_33～hold_42` 共 10 次：**10/10 完成并触发目标锁存、10/10 在目标点附近稳定结束**，closest 全部 ≤0.006 m；`hold_42` 的停让也由保持控制成功恢复。跟踪丢失全部恢复（每轮 2～22 次）。
- 仍存在但本批未导致失败的边缘问题：Nav2 偶发 status=4 points=1 会通过 `kept_path=true` 保留原路径；极少数轮次可能出现短暂 status=6 空路径并触发停让保持（`hold_42` 已恢复，`hold_31` 此前未恢复），这是后续可继续优化的路径阻塞/残影问题。

### Nav2 中段/目标前 status=6 空路径残影过滤（20261222）

- 根因补充：`hold_47` 之后的目标前 status=6 不是真实动态障碍，而是 RTAB OctoMap 在目标附近残留的静态/映射残影团：
  - `hold_31` 目标附近残影连通域 14 格，全部在静态壳内，旧阈值 `min_component=8` 未能滤除；
  - `hold_44` 目标附近残影连通域 83 格，静态壳占比 0.88，仅靠 `min_component=16` 的全静态规则仍保留；
  - `hold_48` 目标残影团静态壳占比 0.83，`hold_51` 为 0.79，低于旧 0.85 阈值，导致 Nav2 日志持续报 `goal is occupied with no tolerance`，返回 status=6 空路径。
- 修复：
  - `stage3/slab_filter.py` 的 `filter_slab_mask` 支持 `static_fraction_threshold`：连通域中若 ≥该比例的格都落在静态一致性壳（0.90 m）内，则整体过滤；
  - 默认阈值从 0.85 调整为 **0.75**（`live_nav2_replanner.py`、`run_b0_live_opti_acoustic.py` 同步），继续保留独立动态障碍（远离静态壳时占比接近 0）；
  - 单元测试新增 0.75 阈值下 11/14（0.79）残影团删除、10/14（0.71）混合团保留，以及目标前残影回归测试；相关测试 **27 passed, 1 skipped**。

### 0.75 静态占比阈值验证（hold_53～hold_57）

| run | 结果 | tracking_loss | Nav2 | closest-to-goal | 说明 |
|---|---|---:|---|---:|---|
| `dynamic_hold_53` | 到达目标并锁存 | 2/2 | 24 成功 / 19 status=4 points=1（kept_path=true） | 0.0019 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_54` | 到达目标并锁存 | 11/11 | 42 成功 / 14 status=4 points=1 | 0.0012 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_55` | 到达目标并锁存 | 19/19 | 44 成功 / 18 status=4 points=1 | 0.0019 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_56` | 到达目标并锁存 | 1/1 | 34 成功 / 13 status=4 points=1 | 0.0026 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_57` | 到达目标并锁存 | 6/6 | 28 成功 / 17 status=4 points=1 | 0.0002 m | 无 stop、无 status=6、无 `-11` |

- 本批 **5/5 completed=true、5/5 触发 goal_arrival_latched、5/5 稳定停在目标点 0.003 m 内**；全部无 `nav_plan_stop`、无 `survey_corridor_exceeded`、无 `stonefish=-11`，所有 tracking_loss 恢复。
- 之前 0.85 阈值下 `hold_48/51` 曾在目标前出现连续 status=6 空路径；0.75 阈值下当前 5 轮没有再出现 status=6（仅出现 `status=4 points=1, kept_path=true` 的保留原路径提示），目标格被残影占据的问题消除。

### 0.75 阈值追加重复验证（hold_58～hold_62）

| run | 结果 | tracking_loss | Nav2 | closest-to-goal | 说明 |
|---|---|---:|---|---:|---|
| `dynamic_hold_58` | 到达目标并锁存 | 19/19 | 31 成功 / 12 status=4 points=1（kept_path=true） | 0.0041 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_59` | 到达目标并锁存 | 6/6 | 47 成功 / 11 status=4 points=1 | 0.0008 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_60` | 到达目标并锁存 | 25/25 | 44 成功 / 15 status=4 points=1 | 0.0008 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_61` | 到达目标并锁存 | 3/3 | 38 成功 / 7 status=4 points=1 | 0.0058 m | 无 stop、无 status=6、无 `-11` |
| `dynamic_hold_62` | 到达目标并锁存 | 37/37 | 42 成功 / 20 status=4 points=1 | 0.0007 m | 无 stop、无 status=6、无 `-11` |

- 合并 `hold_53～hold_62`：**10/10 completed=true、10/10 触发目标锁存，10/10 在目标 0.0058 m 内稳定结束**；全部无 `nav_plan_stop`、无 `status=6` 空路径、无 `survey_corridor_exceeded`、无 `stonefish=-11`；所有 tracking_loss 均恢复（每轮 1～37 次）。
- `status=4 points=1`（kept_path=true）仍偶发，但不影响路径更新和到达目标。

## 复现

```bash
# 完整地图采集（示例：分支分段观测；其余三路同理）
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_plan_branch_seg_01 200 \
  --wide-survey --wide-second-branch --wide-segmented \
  --rtabmap-memory-thr 0 --rtabmap-time-thr 0 --echo-pose-graph-feedback

# 离线处理流程（在容器内/仓库根目录）
python3 stage3/run_native_3d_plan.py <out_native3d> --derived <run>/raw \
  --start-map 1.0 0.0 -2.1 --goal-map 8.8 0.6 -2.1
python3 stage3/fuse_fls_free_space.py --bag <run>/raw --scene <run>/config_snapshot/robot.scn \
  --volume <native>/native_map/planning_volume.npz --out <fls_free>
# scan 轮额外加 --no-return-range 2.0
python3 stage3/fuse_multi_run_volume.py --base <branch_seg_fls_free>/planning_volume.npz \
  --add <branch_fls_free>/planning_volume.npz <wide_fls_free>/planning_volume.npz <scan_fls_free>/planning_volume.npz \
  --out evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04 --close-voxels 1
python3 stage3/fuse_omniscan3d_volume.py --bag <wide>/raw --scene <wide>/config_snapshot/robot.scn \
  --volume <multi>/planning_volume.npz --out <multi_omni_wide>
python3 stage3/fuse_omniscan3d_volume.py --bag <branch_seg>/raw --scene <branch_seg>/config_snapshot/robot.scn \
  --volume <multi_omni_wide>/planning_volume.npz --out evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni
python3 stage3/project_native_volume_safe_union.py <multi_omni>/planning_volume.npz <multi_omni>/safe_union \
  --clearance 0.55 --min-depth 1.5 --max-depth 3.5
python3 stage3/run_live_map_nav2_probe.py <multi_omni>/safe_union <multi_omni>/nav2_probe_safe_union \
  --start 1.29 0.03 --goal 7.47 0.27 --robot-radius 0.05 --inflation-radius 0.10 --domain 229

# 动态 Nav2 闭环
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_plan_dynamic_01 205 \
  --moving-obstacle --fls-safety --fls-safety-trigger 0.30 --fls-safety-clear 0.42 \
  --nav-online --nav-online-period 2.0 --nav-live-3d-slab \
  --nav-robot-radius 0.05 --nav-inflation-radius 0.10 --nav-replanner-clearance 0.05 \
  --nav-static-filter-voxels 10 --nav-slab-confirm-frames 2 --nav-slab-window-frames 4 \
  --nav-base-map <multi_omni>/safe_union/stitched_octomap_grid.npz \
  --nav-path <multi_omni>/nav2_probe_safe_union/result.json \
  --nav-volume <multi_omni>/planning_volume.npz \
  --echo-pose-graph-feedback
```

## 证据路径

- 最终 3D planning volume（含 Echo 自由空间 + 两个 Omni 占据融合）：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/planning_volume.npz`
- 最终 2D 安全底图：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/safe_union/stitched_octomap_grid.npz`
- 硬走廊底图：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/hard_corridor_m12/stitched_octomap_grid.npz`
- 静态 Nav2 路径：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_multi_04_omni/nav2_probe_safe_union/result.json`
- 动态 Nav2 运行：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_dynamic_01/`
- 采集运行：`plan_wide_02`、`plan_branch_01`、`plan_branch_seg_01`、`plan_scan_02`（均在 `evidence/phase3/`）
- 工具修复备份：`.local/backups/planning-volume-20261222/fuse_fls_free_space.py.bak`
