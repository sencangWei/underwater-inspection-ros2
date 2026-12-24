# 20261222 一条命令盲设目标点：边建图边导航到点锁存

状态：active（清水验证通过）

## 目标

一条命令只给目标点，不预置路径：启动仿真/定位/建图/规划/控制，机器人自动规划并边行进边建图，到点后锁存位姿/深度/航向进入定点保持。

```bash
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_blind_goal_clear_05 232 \
  --blind-goal 7.0 0.2 --rtabmap-memory-thr 0 --rtabmap-time-thr 0
```

## 实现

- `stage3/run_b0_live_opti_acoustic.py` 新增 `--blind-goal X Y`、`--blind-goal-margin-m`、`--blind-goal-resolution-m`：
  - 自动开启 Echo 姿态图反馈（统一 `stage3_map` frame）、`--nav-online`、`--nav-replan`、`--nav-live-3d-slab`、`--fls-safety`，并默认 `nav-online-period=2.0 s`；
  - 生成合成底图 `base_map.npz`：在目标与起点周围留 margin 的自由先验，只把 pilot 既有硬安全走廊（箱体 0.45 m、主柱 1.2 m、侧柱 1.0 m；与 `live_opti_acoustic_box_loop.py` 一致）标为禁入区；实时 RTAB/OctoMap 障碍由 3D slab 过滤层在线叠加；
  - 生成只含一个目标点的 `initial_path.json`，供 Nav2 重规划器把目标传给在线规划；
  - `sonar_graph` 可叠加使用；本次清水验证用默认 `visual_rtab` + 自动 Echo 反馈。
- `stage3/live_opti_acoustic_nav_route.py` 新增盲设等待模式：
  - 环境变量 `STAGE3_LIVE_NAV_WAIT_FOR_PLAN=1` 时，单点目标文件也是合法的；初始 `PLAN_STAGE=[]`、`NO_PATH=True`，在收到第一条有效 `/stage3/nav/plan_path` 前保持当前位姿/深度/当前航向；
  - 收到有效路径后解锁跟踪；到目标 0.15 m 内沿用既有 `GOAL_HOLD_LOCAL` 锁存当前位姿、深度、航向进入定点保持；
  - 盲设默认给任务时长留出导航延迟/等待余量。
- `stage3/live_opti_acoustic_nav_route.py` 的后段已测试：无路径保持、路径解锁、目标锁存、积分清零；本次新增盲设等待单测和合成底图单测。

## 清水在线验证

- 成功轮：`evidence/phase3/B0_live_opti_echo_omniscan3d_blind_goal_clear_05`。
- 目标：`(7.0, 0.2)` m（`stage3_map`）；路线：宽度循环外无预置路径，盲设目标在线规划。
- 结果：
  - `completed=true`，`trial_run_completed=true`，`capture_complete=true`；
  - tracking_loss 41/41 恢复；
  - Nav2 目标请求 55 次、成功 54 次、失败 1 次；无 `nav_plan_stop`/`survey_corridor_exceeded`/`stonefish=-11`；
  - `goal_arrival_latched`：position `[7.0, -0.2]`（本地 NED），depth `2.1 m`，yaw `-1.618 rad`；
  - `task_finished` 且 `task_reference_completed=true`；
  - 运行目录内有 RTAB 地图数据库、OctoMap/规划记录、pilot trace。
- 录屏：`E:\B0\recordings\blind_goal_clear_05_20261222_174946.mp4`（约 22 MB，10 fps 桌面录屏）。
- 前期失败记录（保留在 `*_failed` 证据，不删除）：
  - `blind_goal_clear_01`：启动/恢复环境异常，tracking_loss 128 次，pilot 恢复失败；
  - `blind_goal_clear_02`：安全走廊未纳入合成先验，绕柱时离主柱 1.18 m < 1.20 m，触发 `survey_corridor_exceeded`；
  - `blind_goal_clear_03/04`：实时 2D 占据图近距鬼影格堵住 Nav2（status=6），已改为开启 3D slab 残影过滤并加入安全禁入区。

## 与调研资料的差距

当前盲设实现是“已证实清水场景 + 合成安全底图 + Nav2 在线重规划 + 到点锁存”的第一版。资料中建议的未知区有限代价 κ（D* Lite/乐观搜索）、死胡同拓扑记账与 frontier 回溯、停车距离声呐限速、定位协方差膨胀等尚未接入；后续在清水稳定后按层补。

## 20261222 反馈时序与 tracking_loss 平滑改进

定位：
- `blind_goal_clear_05` 的 41 次 tracking_loss 中，6 次是反馈契约明确 `stale_source_stamp`，35 次触发前后状态仍为 `selected_source_admitted / horizontal_valid=true`；整轮状态快照里 `estimator_reported_invalid` 只有 7 个，说明主要不是视觉前端持续丢特征，而是反馈新鲜度/配对时序触发 pilot 的 admitted 空窗。
- 后续 `blind_goal_clear_06/07` 期间检测到 `NarakaBladepoint` 占用 GPU 88.7%，`06` 的 82 次 tracking_loss 全部是 `stale_source_stamp`，`07` 启动阶段 `not_ready_before_start_deadline`；确认 GPU 竞争会造成相机不 ready 和源时间戳过期。

改动：
- `stage2/feedback_contract_node.py`：`publish_snapshot()` 先发布配对 odometry，再发布 status，避免消费端先看到新有效状态但配对 odometry 尚未到达的瞬时窗口。
- `stage3/live_opti_acoustic_survey_reference.py`：通过源码补丁给冻结 pilot 增加：
  - `admitted()` 诊断 `admit_cause`（`no_status`、`status_invalid:<reason>`、`pair_pending`、`stale_age`、`no_fresh_pair`、`bad_quaternion`、`nonfinite`）；
  - 当新 status 已有效但同时间戳 odometry 尚未到达（`pair_pending`）时，最多 120 ms 保持上一 XY/yaw 控制指令，不超龄使用旧位姿、不改变 350 ms 准入合同；超过宽限仍按原逻辑丢失；
  - `tracking_loss` 事件记录 `cause`。
- 新增源码补丁编译/关键标记测试，stage3 runner/blind goal 测试通过；随机图形负载必须干净。

验证（清 GPU 环境，`blind_goal_clear_08`）：
- `completed=true`、`trial_run_completed=true`、`task_reference_completed=true`；
- tracking_loss **1/1 恢复**（`status_invalid:stale_source_stamp`），累计暂停 **0.35 s**；相比补丁前 `blind_goal_clear_05` 的 41/41 次、累计 12.86 s 明显下降；
- Nav2 目标请求 25 次、成功 23 次、失败 2 次，无 `nav_plan_stop`；
- `goal_arrival_latched`：本地位置 `[7.0, -0.2]`，深度 `2.097 m`，yaw `0.2039 rad`；随后保持到 task_finished；
- 说明：这是干净 GPU 下的一次验证，后续仍需在 GPU 干净环境做重复统计；游戏/GPU 竞争会直接破坏相机帧与反馈时效，不能当作算法失败。

### 重复稳定性测试与后续修复

- 干净 GPU 后首批 `blind_goal_clear_09/10/11`：0/3 完成。
  - `09`：到点锁存后在保持期真实位置缓慢漂到侧柱，触发 `scene_contact: collision_pillar_side`；反馈估计仍停在目标附近。
  - `10/11`：Nav2 短暂发布空路径时 `on_path` 清空 `PLAN_STAGE`，pilot 走廊检查退回起点—目标直线，而机器人在绕柱路径上，误触发 `survey_corridor_exceeded`。
- 修复：`on_path` 空路径只置 `NO_PATH=True` 保持，保留上一条有效路径几何用于保持/走廊检查；新增单测。
- 修复后 `12/13/14`：1/3 完成；`12` 仍绕主柱切内到离柱心 1.19 m，`13` 空路径保持期间漂到主柱；`14` 成功但暴露到点锁存后 `NO_PATH` 分支会按当前位置重新锁 hold。
- 再修复：
  - `live_opti_acoustic_nav_route.reference()`：`GOAL_HOLD_LOCAL` 优先级高于 `NO_PATH/HOLD_LOCAL`，到点后不会再改 hold 目标；
  - 盲设合成底图安全禁入区在 pilot 硬走廊外统一加 0.35 m 跟踪/控制余量（箱体 0.80 m、主柱 1.55 m、侧柱 1.35 m）。
- 最终配置重复 `15/16/17`：**2/3 完成**。
  - `15`：`completed=true`，tracking_loss 6/6 恢复（全部 `stale_source_stamp`），累计暂停 1.57 s，到点 `[7.0, -0.2]`，depth 2.098 m，保持到 task_finished；
  - `16`：`completed=true`，tracking_loss 15/15 恢复，累计暂停 3.44 s，到点 `[7.0, -0.2]`，保持到 task_finished；
  - `17`：Stonefish 进程 `-11` 崩溃（Mesa/显示环境侧），pilot `survey_clock_watchdog`，未完成；不是导航/反馈补丁报错。
- 当前剩余问题：
  - tracking_loss 已主要收敛为 SVIn2 输出 `stale_source_stamp`，仍会在每轮造成 1.6～3.4 s 累计暂停，丝滑度仍受 SVIn2/反馈输出延迟影响；
  - Stonefish 偶发 `-11` 仍会打断重复轮次；
  - 长保持期真实位姿漂移/碰撞（`09` 类）需要继续查 SVIn2 在静止/低纹理视角下的估计与持续输出行为。

### 三个稳定性问题的修复

1. Stonefish 偶发 `-11`：
   - 之前 `STAGE1_SKIP_GL_FLUSH` 只跳过不呈现分支的 `glFlush`，正常窗口模式仍调用 `SDL_GL_SwapWindow`；core 栈仍落在 Mesa `libgallium` 的 swap/flush 路径（地址 +0xce022c）。
   - 在本地 `GraphicalSimulationApp.cpp` 增加 `STAGE1_SKIP_GL_SWAP=1`，跳过窗口 swap 和 flush；重编译安装 `core-install/lib/libStonefish.so`（含 `STAGE1_SKIP_GL_SWAP` 字符串，约 7.8 MB）；`.local/run_echo_short_opts.sh` 传入该环境变量。
   - 修复后 `blind_goal_clear_18～24` 七轮 `stonefish` 均正常退出（0），未见 `-11`。

2. SVIn2 `stale_source_stamp` tracking_loss：
   - 统计反馈状态：p50 源龄约 110～120 ms、p90 约 160～170 ms、p99 约 190～220 ms，偶发跨过 250 ms 阈值。
   - pilot 补丁将 `pair_pending` 去抖扩展到 `status_invalid:stale_source_stamp / no_fresh_pair / stale_age`：连续 120 ms 内只保持上一控制指令，不超龄使用旧位姿；超过宽限仍按原 fail-closed 逻辑进入 loss。
   - 修复后各轮 tracking_loss：`19/20/21/22/23/24` 分别为 1/1/1/1/3/1 次，累计暂停多为 0.28～0.32 s（`23` 为 2.0 s）。

3. 到点保持漂移/碰撞：
   - 目标保持期每 2 s 清一次位置控制器积分，避免积分连续累积；
   - 在 `GOAL_HOLD_LOCAL` 状态下，反馈误差 ≤ `GOAL_HOLD_DEADBAND_M=0.20 m` 时把控制器误差/速度置零，避免 SVIn2 静止视角下的小漂移被放大成持续推力；
   - 保持期未再出现 `09/18` 类撞柱；`19/20/23/24` 均在目标处保持到 task_finished。

其他修复：
- Nav2 连续 3 次规划失败后自动退回底图安全区规划（`--nav-base-fallback-after-failures 3`）；`24` 触发了 fallback 并成功完成。
- pilot 在盲设任务结束时检查 `GOAL_HOLD_LOCAL`：未到点不再报 `task_finished` 成功，而是 `run_failed reason=blind_goal_not_reached`。

最终这批 `22/23/24`：**2/3 完成**（23、24 成功；22 在靠近目标处路径跟踪偏到 0.9 m 外触发 `survey_corridor_exceeded`，属于剩余导航跟踪稳定性问题，不是上面三个已修问题中的 Stonefish 崩溃或保持碰撞）。

### 22 路径跟踪偏离修复

- 根因：`live_opti_acoustic_nav_route._lookahead_target()` 在机器人偏离当前路径超过 1.2 m 时返回 `PLAN_STAGE[0]`（路径起点），不是最近路径点；目标附近或绕柱误差增大后会把机器人往起点拉，形成来回摆动极限环，最终偏离超过 0.8 m 触发 `survey_corridor_exceeded`。
- 修复：偏离超过 1.2 m 时返回当前路径上的最近投影点（`proj`）及对应深度插值，新增单测。
- 另修复：Stonefish 加载画面线程里的 `SDL_GL_SwapWindow` 也纳入 `STAGE1_SKIP_GL_SWAP`，解决偶发启动加载阶段 `-11`。
- 验证：`26/27/28/29` 均在路径跟踪修复后完成并到点保持；`25` 是加载画面 swap 修复前的崩溃；`30` 到点成功后因末尾一次持续 >2 s 的 `stale_source_stamp` 触发 `bench_reference_recovery_not_available`，未再出现路径跟踪偏离/`survey_corridor_exceeded`。

### 末尾保持期 stale 恢复失败修复

- `30` 末尾数据：`stale_source_stamp` 从 1639.16 持续到 1640.4（约 1.3 s），1641.0 起有效状态恢复；pilot 需要连续 2 个新有效状态才能恢复，总恢复时间约 2.1 s，刚好超过 per-loss 的 2 s 上限。
- pilot 补丁：目标保持锁存期间（`NAV_ROUTE.GOAL_HOLD_LOCAL is not None`）单个 loss 的恢复等待从 2 s 放宽到 8 s；期间仍发送零推进/压力定深，运动阶段仍维持 2 s fail-closed。超过 8 s 仍报 `bench_reference_recovery_not_available`。
- 验证：`blind_goal_clear_31/32` 均完成并到点保持（loss 各 1 次、暂停分别 0.56/0.27 s）；`33` 是 Stonefish 运行中 `-11` 崩溃（不是 stale 恢复逻辑）。

### 33 的 Stonefish -11 再定位与修复

- 用完整 core + 匹配 Mesa 库还原栈，发现真正崩溃点不是 `glFlush`，而是：
  - `OpenGLFLS::UpdateTransform()` → `glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY)` → Mesa 25.0.7 D3D12 `libgallium +0xce022c`；
  - 之前的 skip `glFlush` / `glSwap` 只规避了窗口呈现路径，没有规避 FLS 的 PBO 映射读回路径。
- 修改本地 `OpenGLFLS.cpp`：
  - 曾先改用 `glGetBufferSubData`，但在声纳主图盲设 `sonar_02` 中仍复现同一 Mesa 崩溃路径（core 栈仍在 `OpenGLFLS::UpdateTransform` 内），说明 PBO 读回路径仍有缺陷；
  - 最终方案：不再使用 PBO，`DrawLDR()` 用 `glGetTexImage` 直接读入主机内存缓冲区 `outputHost_` / `displayHost_`，`UpdateTransform()` 直接发布这两个缓冲区；新增成员在 `OpenGLFLS.h`。
- 重新编译安装 `.local/stage2-sample-clock-fls/core-install/lib/libStonefish.so`。
- 验证：
  - `blind_goal_clear_34～39`（`glGetBufferSubData` 阶段）6/6 完成；
  - 最终 `glGetTexImage` 主机内存方案后，清水声纳主图 `blind_goal_sonar_04/05/06` **3/3 完成**，Stonefish 均退出 0，Echo 帧 1592～1616、Omni 两路各约1593～1618帧，均 decode_errors=0；tracking_loss 各 1 次、累计暂停 0.47/0.28/0.23 s，到点锁存 `[7.0, -0.2]` 并保持到 `task_finished`。
  - `blind_goal_sonar_01/03` 也完成；`sonar_02` 是最终 PBO 修复前的 `-11` 崩溃（与最终方案无关）。

### 空路径 / live overlay 死锁修复（`sonar_10_failed`）

- 现象：`blind_goal_sonar_10_failed` 在 `x≈5.69` 处 Nav2 多次出现 `goal is occupied with no tolerance` / `no valid path found`，pilot 收到空路径后进入保持，重规划器随后因 live overlay 把当前位姿判不安全而不再发请求，形成死锁，最终 `blind_goal_not_reached`。
- 根因：`live_nav2_replanner.py` 的 `base_fallback_after_failures=3` 只统计连续失败，中间短暂成功会清零，所以从未触发底图回退；`point_safe(nav_safe, pose)` 为假时直接 return，即使底图该位姿安全也不尝试回退。
- 修复：
  - 新增 `live_unsafe_fallback_reason()`：live overlay 判定当前位姿或目标点不安全、但底图对应位置安全时返回 `pose_unsafe_live` / `goal_unsafe_live`；
  - 新增 `fallback_to_base(reason)`：切换 `live_fallback=True`、记录 `nav2_base_fallback` 并立即发布底图；原连续失败回退复用此方法；
  - 切换后重算安全栅格并继续重规划。
- 验证 `blind_goal_sonar_14/15/16`：
  - **3/3 完成**，每轮均触发一次 `nav2_base_fallback reason=pose_unsafe_live` 后恢复导航并到点锁存保持；
  - tracking_loss 分别为 5/4/2 次全部恢复，累计暂停 9.53/5.98/3.34 s，Stonefish 均退出 0；
  - 入图保持高：`rtab_links_sent` 为 119/185、104/149、83/139，`rtab_links_failed=0`，WM 节点 232/228/220；
  - 测试 23 passed。
- 追加 `blind_goal_sonar_17/18/19`：
  - **3/3 完成**，均触发 `nav2_base_fallback reason=pose_unsafe_live` 后恢复并到点锁存保持，Stonefish 均退出 0；
  - tracking_loss 分别 3/1/1 次全部恢复，累计暂停 8.50/0.24/0.30 s；
  - `rtab_links_sent` 为 76/153、121/176、129/171，`rtab_links_failed=0`，WM 节点 221/215/222，type4 链接 150/242/238 行。

### tracking_loss 长失锁与 pose_unsafe_live 误触发收敛（20261223）

- 现象与根因：
  - `12～19` 中保持期长时间 `tracking_loss` 与 RTAB `Maps update` 1～3 s 尖峰重合；`RGBD/LinearUpdate=0.001` + 每帧 Echo 用户闭环让 RTAB 频繁重图优化，期间 SVIn2 输出延迟越过 250 ms；
  - `pose_unsafe_live` 每轮在绕过主柱约 `(2.3,-1.1)` 处触发，fallback 诊断显示 live slab 在机器人 0.17～0.44 m 处有数十个底图为空的伪障碍格子（`Grid/RangeMin=0.7` 和0.60 m 半径均无法根除，判断为 RTAB 累积伪障碍）。
- 修复：
  - Echo→RTAB 用户闭环增加 `--rtab-link-min-interval-s`，`sonar_graph` 预设2.0 s；仍保留入图，但把每条约束触发的重图优化频率降下来；
  - RTAB-Map 进程限制 `OMP_NUM_THREADS=4`、`OPENBLAS_NUM_THREADS=1`，避免优化线程占满全部 CPU 抢占 SVIn2；
  - `live_nav2_replanner` 增加 `--slab-pose-ignore-radius`（盲设预设0.40 m），在 `process_octomap_slab` 和 `combined()` 中过滤/清除机器人近场 live slab 伪障碍，不修改底图障碍；
  - 去掉 `goal_unsafe_live` 立即回退；目标障碍交回 `planning_failures=3` 连续失败回退，保留 `pose_unsafe_live` 与失败计数兜底。
- 验证（清水 `sonar_graph` 盲设，原速1×）：
  - `sonar_20～27` 共8轮：全部完成，每轮 `tracking_loss=1`、均为开头短失锁0.20～0.30 s，保持期长失锁消失；
  - `sonar_22～27` 连续6轮未再出现 `pose_unsafe_live`；
  - 入图：`rtab_links_queued` 28～43、`rtab_links_sent` 18～38（throttled 90～142），`not_in_wm` 2～9，`failed=0`；
  - 测试23 passed。
- 剩余问题：`sonar_23～27` 仍因 live slab 在路径/目标附近存在成片伪障碍触发 `planning_failures=3` 后底图回退（每轮一次，之后正常到点保持）；这不是 `pose_unsafe_live` 误触发，后续若要消除需单独定位 RTAB 伪障碍来源或调整 live slab 过滤。

### particles 关闭验证（`sonar_28_failed`）

- 为定位 live slab 成片伪障碍，解码 `sonar_27` 的 `/stage3/map/cloud_map`：fallback 时伪障碍格子 `(6.61, 0.07)` 周围 0.35 m 内有 163 个原始点云点，z 分布 -2.73～-0.78 m（97 个落在 slab `[-2.6,-1.8]`），位于无场景物体的开放水域；场景 `world.scn` 为 `<particles enabled="true" />`，判断为 Stonefish 悬浮颗粒（marine snow）造成的立体伪深度点，被 RTAB 累积进 `octomap_full`。
- 增加 `--no-water-particles` 开关（快照 `world.scn` 将 `particles enabled` 改为 `false`），测试 24 passed；跑 `sonar_28_failed`：
  - 关闭 particles 后任务未完成：约 29 s 时 FLS safety 触发（0.258 m）后 `scene_contact collision_pillar_side`，pilot 退出2；
  - 同时 `map_feedback.jsonl` 全为0修正，`unified_map_tf_summary` 出现 `rtab_step_rejections=480`，RTAB 视觉图更新被拒绝；说明关闭 particles 同时削弱了 clear-water 视觉特征/RTAB 图更新，不能直接作为生产修复。
- 结论：particles 确实是伪障碍来源，但简单关闭会损伤视觉定位；后续应保留 particles，改为过滤 RTAB 立体点云中的颗粒伪点/限制 live slab 对弥散颗粒的累积，或在不清除视觉特征的前提下处理。

### live slab 3D 半径离群点过滤（ROR，20261223）

- 离线分析 `sonar_27` 的 `octomap_full` slab 叶子：伪点区局部邻居数明显低于真实障碍；`R=0.20 m、min_neighbors=16、passes=2` 时伪点 175→8、主柱 225→211、侧柱 567→561。
- 实现：
  - `stage3/slab_filter.py` 新增 `radius_outlier_filter()`；
  - `stage3/live_nav2_replanner.py` 在 2D 投影前执行 3D ROR（默认 `--slab-ror-radius 0.20 --slab-ror-min-neighbors 16 --slab-ror-passes 2`）；
  - `stage3/run_b0_live_opti_acoustic.py` 增加对应 `--nav-slab-ror-*` 参数并传给 replanner；
  - 单测 `test_radius_outlier_filter_keeps_dense_surface_and_drops_particles`，25 passed。
- 清理：E 盘 B0 磁盘内 `evidence/phase3/*/raw` 旧录包已清理 415.2 GB（保留 `sonar_27` raw 和所有 summary/config/db），`evidence/local-b0` 保留；同时 `e2fsck` 修复了满盘导致的 B0 ext4 `emergency_ro`。
- live 验证：
  - `sonar_30`：完成；ROR 后 fallback 时 goal 附近 live 伪障碍由原 152 个降到 **1 个**，但到点后 Nav2 返回 `status=4 points=1` 被误计为连续规划失败，触发一次 `planning_failures` 回退；
  - 增加“目标 0.25 m 内跳过周期重规划”后 `sonar_31`：**完成，无任何 `nav2_base_fallback`**，`nav2_replan_failed=1`，tracking_loss 仅开头 1 次（0.19 s），到点锁存 `[7.0, -0.2]` 并保持；25 passed。
  - 追加 `sonar_32/33/34` 三轮：**3/3 完成**，均无 `nav2_base_fallback`，`nav2_replan_failed=1`；tracking_loss 为 1/0/1 次，均为开头短失锁 0.34/0/0.25 s；三轮均到点锁存 `[7.0, -0.2]` 并保持；入图 `rtab_links_sent` 32/39、32/37、28/32，`rtab_links_failed=0`，WM 节点 232/229/219，Stonefish 均退出 0。

### 清水往返闭环建图验证（20261223）

- 新增 `--blind-round-trip`（配合 `--blind-goal X Y`）：
  - 初始目标序列写入 `initial_path.json` 的 `goals=[[X,Y],[0,0]]`；
  - Nav2 replanner 到达第一个目标 0.20 m 内并保持 0.8 s 后自动切换第二个目标（起点），发 `nav2_goal_switched`；
  - pilot `on_path` 收到新终点后解除旧 `GOAL_HOLD_LOCAL`，重新跟踪返航路径；返航回到起点并重新锁存才算完成；
  - 任务时长按全部 goals 路径长度计算，测试更新 25 passed。
- 验证 `B0_live_opti_echo_omniscan3d_blind_roundtrip_01/02/03`（清水 sonar_graph，目标 `(7.0,0.2)` → 起点 `(0,0)`）：
  - **3/3 完成**并均在 `[7.0,-0.2]` 和 `[0.01,-0.01]` 产生两次 `goal_arrival_latched`，均触发一次 `nav2_goal_switched` 并返航锁存起点；Stonefish 均退出 0；
  - tracking_loss：01 为 2 次（含返航保持期 5.97 s 长恢复），02/03 各 1 次（0.29/0.27 s）；
  - 回环/入图：01 有 455 keyframes、54 selected_closures、返航段 Echo loops=21、`rtab_links_sent=18/22`、RTAB type4=36 行（18 对）；02 为 161 keyframes、4 closures、loops=106、RTAB links=2；03 因 Echo 扫描低点数偏高（2092/2810）keyframes=136、closures=0、RTAB links=0；
  - 02/03 途中各有一次 `planning_failures` 底图回退后恢复完成（03 fallback 时仍有 230 个 live 伪障碍，说明 ROR 对更长时程累积伪障碍只能部分抑制，后续可继续调 ROR 参数/源头过滤）。

### Echo 低点数与往返闭环改进（20261223）

- 诊断：
  - `roundtrip_02/03` 的 `low_point_scans` 为 1962/2092（约 70%），但轨迹 trace 显示这主要是静止悬停、朝开阔水域时 Echo/Omni 窄垂直视场回波少造成的；行驶段 keyframe 基本满帧（02 约 160 个，03 约 136 个）。
  - 用 `roundtrip_04` 验证 `--echo-min-intensity 18`：`low_point_scans` 仍 1967，说明不是强度阈值30导致的，真正较少的是物理回波。
  - 用 bag 里程计和 keyframe 时间对应分析：`roundtrip_04` 返航63个 keyframe 与出航99个 keyframe 中，距离≤0.8 m 的候选377对，但 yaw 差中位约130°，被 `loop_max_yaw_diff_rad=75°` 挡到只剩8对，才是往返闭环起不来的主因。
- 修复：
  - `echo_pose_graph_node.py` 增加 `--loop-max-yaw-diff-deg`、`--min-intensity` 可配置参数；
  - `run_b0_live_opti_acoustic.py` 增加 `--echo-loop-max-yaw-diff-deg`，并让 `--blind-round-trip` 默认把回环候选航向差门限放宽到 **180°**（ICP inlier/残差/修正门限仍保留）。
- 验证：
  - `roundtrip_05`（显式 180°，min_intensity18）：候选439、接受15、selected_closures=7、RTAB links 3，完成，unified 最大平移偏差0.02 m；
  - `roundtrip_06`（默认 180°，min_intensity30）：完成、两次到点锁存起点；候选424、接受152、selected_closures=13、RTAB links 2（queued3, failed0），unified 最大平移偏差0.078 m、旋转0.0032 rad；
  - 结论：回程反向航向不再被门限挡死，往返闭环恢复；`low_point_scans` 高仍是静止悬停窄视场的固有现象，不影响行驶段闭环。
  - 追加稳定验证 `roundtrip_07/08/09`（默认 180°）：
    - **3/3 完成**并均两次到点锁存、返航回起点；tracking_loss 各 1 次（0.22/0.28/0.27 s）；09 途中有一次 `planning_failures` 底图回退后恢复；
    - 07：候选645、ICP接受84、selected16、RTAB links 5（queued5）；
    - 08/09：候选240/381，但 ICP 接受0、selected0、RTAB links0；
    - 08 离线回放诊断：240 个候选中 210 个 `init_match`（初始位姿下 0.3 m 内匹配不足）、20 个 Hessian 条件数失败、9 个步长超限、1 个法向过滤失败；说明反向视角时 keyframe 点云与 raw odom 初值重叠不足，闭环稳定性仍受初始 ICP 对齐/点云视角差异限制。
    - 结论：往返任务执行和返航锁存稳定，但 Echo 反向闭环入图还不是每轮稳定，后续需要改 ICP 初始化/多视角点云匹配策略。

### 返航起点恢复初始 yaw 修复反向闭环（20261223）

- 根因：Echo/Omni 都只覆盖前向半空间（Echo ±60°、Omni ±90°），返航时朝向与去程相反，点云天然重叠不足；仅放宽航向门限无法稳定匹配。
- 修复：`live_opti_acoustic_nav_route.py` 在 `--blind-round-trip` 返回最终起点锁存时，把目标 yaw 设为初始 `anchor[3]`（起点重新面向出发方向），使终点保持时重新看到与出发相同的场景，形成同视角闭环。
- 验证 `roundtrip_10/11/12`（默认 180° 往返回环门限）：
  - **3/3 完成**并两次到点锁存，返航回起点 yaw 均恢复到约 0；
  - `low_point_scans` 从之前 1885～2093 降到 145～169；
  - keyframes 518～524、candidate_pairs 55124～62451、accepted_pairs 17197～43360、selected_closures 319～369；
  - RTAB links `sent` 36/39/38（queued 86/74/80，failed0），type4 链接 72/76/70 行；
  - tracking_loss 01/11/12 为 1/1/3 次（均为开头短失锁 0.26～0.37 s）；11/12 途中各有一次底图回退后恢复；unified 最大平移偏差 0.188/0.305/0.355 m，旋转 ≤0.019 rad。

### 第 2 项残留 fallback 源头滤波试验（20261223）

- `cloud_inputs.py` 增加 RTAB-only `--stereo-median-kernel`（SVIn2 仍读原始 `/bluerov2/stereo`，不影响其视觉跟踪），用于过滤 RTAB 双目图像中的颗粒伪点；
- `roundtrip_14`（median3）：完成、两次到点锁存、tracking_loss 1 次 0.28 s；low_point_scans=114、keyframes243、selected_closures124、RTAB links 43/58 sent、nodes314、type4=84行；
- 但仍有 1 次 `planning_failures` 底图回退（pose4.75,-1.68，live_extra62个、最近0.89 m），说明残余 live 伪障碍不是简单单像素颗粒，图像中值滤波不足以根除；该选项默认关闭，仅保留实验入口。

### 第 2 项残余 fallback 收口（20261223）

- 离线用 `roundtrip_17` fallback 时刻 `octomap_full` 调参：ROR `R=0.20, k=25, 2 passes` 把 pose 1m 内伪障碍从 107 降到 2、最近0.981m，2D障碍格554→209，同时保留160个真实障碍底图格；`k=30` 可降到0。
- 采用：`--nav-slab-ror-min-neighbors` 默认25（2 passes）；`--blind-round-trip` 时 Echo→RTAB 用户闭环限流默认5 s、RTAB OMP线程默认2（其他模式仍4；CPU全隔离尝试在run22导致碰撞，已回退）。
- 验证：`roundtrip_19` 0 fallback/tracking_loss1次0.28s/selected381/links26；`roundtrip_20/21` fallback0但OMP4下RTAB Maps update 1～4.85s拖慢SVIn2，返航保持期多次stale超8s fail；`roundtrip_23`（OMP2）完成、0 fallback、loss0.27s、links12；`roundtrip_24`（默认OMP2）完成、0 fallback、loss0.20s、selected315、links16/16。默认组合下19/20/21/23/24连续fallback=0，27 passed。

### 第 2 项长时 tracking_loss 与 RTAB 慢更新根因收口（20261223）

- 现象：`roundtrip_20/21/29` 返航保持期 SVIn2 输出延迟从 ~130 ms 逐渐累积到 300+ ms，触发多次 `stale_source_stamp`，最终超过 8 s 恢复上限。
- 根因（对照 RTAB-Map 0.23 源码 `GlobalMap::fullUpdateNeeded` / `MapsManager::updateMapCaches`）：
  - 外部 Echo 用户闭环触发图优化后，节点位姿变化超过 `GridGlobal/UpdateError=0.01 m`，RTAB 清空并重新拼所有节点的局部栅格/OctoMap，`RGBD/LinearUpdate=0.001` 下节点数 300+ 导致 `Maps update` 1～5 s；
  - `map_always_update=true` 让每 0.5 s 的更新都从最新帧重新生成局部栅格，增加常驻 CPU；
  - Echo 姿态图在悬停自环时每关键帧对上百个历史关键帧做 ICP（`candidate_pairs` 5.5 万+，p95 250～350 ms、max 0.6～1.0 s），与 SVIn2 抢 CPU，使 SVIn2 积压延迟上升。
- 修复/开源参数：
  - 盲设默认 `GridGlobal/MaxNodes=60`（RTAB 官方参数，只取最近 60 节点在线拼图，DB/图保留全部节点）`--rtabmap-max-nodes`；
  - 盲设默认 `map_always_update=false` `--[no-]rtabmap-map-always-update`；
  - Echo 每关键帧回环候选上限 `--echo-loop-max-candidates`，`sonar_graph` 默认 24（取最近且时间均匀分布候选）；
  - 结构上保留：往返 RTAB 闭环 5 s 限流、OMP2、ROR k25/2 passes。
- 验证：
  - `roundtrip_26`（MaxNodes=60）：0 fallback、slow maps 1 次>0.5 s(2.31)；
  - `roundtrip_27`（MaxNodes=30）：slow maps 归零但 ROR 上下文变小导致 1 次 fallback，不采用；
  - `roundtrip_30`（map_always_update=false）：0 fallback、slow maps max 0.37 s、loss 4 次短失锁；
  - `roundtrip_31`（默认含 candidate cap 24）：完成、0 fallback、tracking_loss 仅开头 1 次 0.33 s、Echo p95 94 ms/max 211 ms、RTAB links 33/33、Maps update 仅 1 次>0.5 s。
  - 默认回归：
    - `roundtrip_32`：完成、0 fallback、两次到点锁存、loss 2 次（0.27/0.32 s）、Echo p95 79 ms、RTAB links 35、nodes459；
    - `roundtrip_33`：完成、0 fallback、两次到点锁存、loss 1 次（0.27 s）、Echo p95 117 ms、RTAB links 35、nodes463；
    - `sonar_35`（单点盲设）：完成、0 fallback、0 tracking_loss、Echo p95 64 ms/max83 ms、RTAB links 37、nodes262、slow maps 最大0.36 s。
  - 结论：第 2 项收口完成：盲设/往返默认配置下 fallback=0，Echo/RTAB CPU 峰值受控，tracking_loss 仅剩开头短失锁（单点可为 0），63 tests passed。

### 演示前尾项复核（20261223）

- RTAB 2～3 s 慢更新复核：`roundtrip_34` 加 `GridGlobal/UpdateError=0.05` 后 `Maps update` 最大 0.41 s、0 次 >0.5 s；`roundtrip_35` 默认配置完成、0 fallback、**0 tracking_loss**、Echo p95 75 ms、RTAB links 31；已把 `UpdateError=0.05` 设为盲设默认。
- 35 s 周期“全系统停顿 2.8 s”核查：WSL 主机侧时钟监控显示窗口内 `time.time()` 跳 1～2.6 s、`time.monotonic()` 仅前进 0.02 s；WSL 空闲态同样重复。该现象是 WSL/Hyper-V 对 CLOCK_REALTIME 的校正跳变，不是仿真/控制停顿；`/clock` 仿真时钟与 monotonic 连续，pilot/Nav2/RViz 用仿真时钟不受影响，仅影响 bag/日志墙钟时间戳；`run35` 中 2.96 s 的 RTAB `Maps update` 也恰与墙钟跳变重合，属计时假象。
- 验证：`run35` tracking_loss 0 次、`sonar_35` 0 次；`roundtrip_32/33` 各 1～2 次短失锁（0.27～0.32 s）；27 passed。
- 墙钟跳变根因修复：WSL 内 Hyper-V `hv_utils` 隐式 timesync 与 `systemd-timesyncd` 周期性 step `CLOCK_REALTIME`。新增 `.local/fix_wsl_clock.sh` 并在 `.local/run_echo_short_opts.sh` 启动前调用：关闭 `timesync_implicit`、停用 `systemd-timesyncd`、使用 `hyperv_clocksource_tsc_page`。修复后连续 45～70 s 监控无墙钟跳变，WSL 与 Windows 时间差稳定约 8 ms；`sonar_38` 端到端 `clock gaps=[]`、任务完成、0 fallback、0 tracking_loss、Echo p95 67 ms、RTAB links 41。

### SVIn2 IMU 传播状态消掉 0.2～0.3 s 短失锁（20261224）

- 现象根因：SVIn2 仅在 10 Hz 相机优化帧发布位姿，输出延迟基准 130～170 ms、帧间隔 100 ms 形成锯齿峰值约 230 ms，250 ms 反馈年龄合同只剩 20～30 ms 余量；单帧处理稍晚就触发 `stale_source_stamp`，pilot 自动恢复但会短暂停顿 0.2～0.3 s。
- 试过相机 15/20 Hz：p99 略降到 200/190 ms，但仍有 1 次约 0.3 s 短失锁且 20 Hz 负载更高，已回退，默认保持 10 Hz。
- 采用标准做法：在 `stage3/native_sonar/build.py` 中 patch `ThreadedKFVio.cpp` / `okvis_node.cpp`：
  - 每次优化计算 `stage2StateMarginals` 后把 `Stage2PoseCov/Stage2SpeedCov/valid/ms` 快照随 optimized state 一起保存；
  - IMU 传播帧（`publishImuPropagatedState: true`）在 `imuConsumerLoop` 复制该快照并附带在 `OptimizationResults`，`publisherLoop` 让 100 Hz odometry 与 100 Hz `stage2_state_quality` 同时间戳成对发布；
  - 放开 `okvis_node.cpp` 中拒绝 propagated state 的 covariance ABI 检查（仍保留固定世界速度/IMU 共位检查）；
  - acceptance 源码树保持原样，补丁在 build.py 的构建副本中应用。
- Runner 新增 `--svin2-imu-propagated-state` 开关（`enable_imu_propagated_state()` 将 snapshot YAML 的 `publishImuPropagatedState` 改 true）；经 `roundtrip_38/39` 两轮往返复验后已改为 Echo 主链路默认启用（仅保留 `--no-svin2-imu-propagated-state` 诊断关闭项），默认二进制 `.local/okvis-echo-omni/okvis_node` 已重编包含该能力。
- 验证：
  - `sonar_41`：任务完成、0 fallback、**0 tracking_loss**，反馈延迟 p50 10 ms / p99 20 ms / max 20 ms，odometry 与 quality 均 100 Hz 且逐条配对 15724/15724；
  - `roundtrip_37`：往返完成、两次到点锁存、0 fallback、**0 tracking_loss**，延迟 p50 10 ms / p99 20 ms，Echo p95 106 ms、RTAB links 34/34；
  - `sonar_42`（重编后的默认二进制）：完成、0 fallback、**0 tracking_loss**，延迟 p50 10 ms / p99 20 ms / max 20 ms，odometry/quality 15707/15707；
  - `roundtrip_38/39`（改默认前复验）：均完成、两次到点锁存、0 fallback、**0 tracking_loss**，Echo p95 156/79 ms，RTAB links 34/31；
  - `sonar_45`（默认真实生效确认，不带开关）：snapshot `publishImuPropagatedState: true`，完成、0 fallback、**0 tracking_loss**，延迟 p50 10 ms / p99 20 ms / max 20 ms，odometry/quality 15710/15710。
- 注意/后续：当前传播帧复用最近一次 10 Hz 优化协方差快照（≤0.1 s 未额外膨胀），优化帧位姿与旧配置一致；100 Hz 反馈使 `feedback.jsonl` 明显变大（单点约 47 MB、往返约 82 MB），后续若上真机需按需限流 trace/日志；现在 Echo 主链路已默认启用（无需开关，`--no-svin2-imu-propagated-state` 仅作诊断）。
- 精度对比（同一路线 `sonar_43` 10 Hz 基线 vs `sonar_44` 传播版，`audit_svin2_covariance.py` 对真值）：xy RMSE 0.133→0.110 m，去趋势 RMSE 0.108→0.057 m；校准后 xy NEES 均值 8.16→4.67（期望 2，仍偏自信但明显改善），95% 覆盖率 0.652→0.675；yaw RMS 0.13→0.61°（传播帧包含 IMU 推算中间朝向，仍 <1°）；`sonar_43` 有 1 次 0.36 s 短失锁，`sonar_44` 0 次。

### 保持漂移根因修复与通用推进器分配（20261224）

- 保持漂移排查：场景 `world.scn/condition.yaml` 明确 `current=[0,0,0]`（清水无流）；`roundtrip_41` 保持段真值漂 0.66 m 不是水流。真因组合：
  1. 保持时机器人俯仰约 0.9°（被动稳性弱、无 roll/pitch 主动姿态控制），垂向推力约 9～10 N 倾斜产生水平分量；
  2. 原 6×8 全 TAM 伪逆把姿态力矩混配到水平推进器（水平推进器有 z 力臂），小 PWM 残差/转子延迟造成水平推力；
  3. `force_to_pwm` 使用单一 T_max，未区分右手性和正/反推力系数（`ktp=0.167, ktn=0.13042`）；
  4. SVIn2 对约 4 mm/s 慢漂不可观测（10 Hz 光流约 0.05 px/帧），反馈停在 0 附近、0.2 m 保持死区内不纠偏。
- 修复：
  - 推进器分配改为**通用数据驱动分配**（不再写死水平/垂向分组）：`tam_from_robot_scn()` 从 `robot.scn` 自动解析每个 actuator 的 origin/rpy/right/正反推力系数，生成 6×N TAM；`solve_box_qp()` 做有界加权最小二乘（含逐推方向相关推力上限）；`force_to_pwm_asymmetric()` 做逐推右手性/正反系数精确逆映射；运行时通过 `B0_ROBOT_SCENE`（或 launch `robot_scene` 参数）指向快照场景。当前仿真 4+4 蓝 ROV 和未来 8 推全斜置/任意布局都用同一套代码，控制器 wrench 接口不变。补丁：`patches/stonefish_thruster_generic_allocation.patch`；测试 `stage3/tests/test_generic_thruster_allocator.py`。
  - pilot 增加主动 roll/pitch 姿态保持（用反馈已输出的**机体系**角速度，修复了之前重复旋转导致大偏航振荡的 bug）；保持迟滞最终为 enter 10 cm / exit 30 cm（10/16 噪声下横向脉冲偏多，30 cm 下 `sonar_52` 精度和保持均改善）；姿态积分带限幅/条件积分。
- 验证：
  - `sonar_47`（强姿态+迟滞）：xy RMSE 0.065 m、去趋势 0.039 m、校准 NEES 2.73、yaw 0.09°；保持 108.5 s 真值漂 0.058 m；偶发 1 次 fallback。
  - `sonar_50`（通用 QP+自动 TAM 最终版）：完成、0 fallback、0 tracking_loss，xy RMSE 0.140 m、去趋势 0.086 m、校准 NEES 5.91、yaw 0.52°；保持 86 s 真值漂 0.20 m（俯仰均值 0.78°）。
  - `roundtrip_44`（通用 QP+自动 TAM）：完成、双锁存、0 fallback、0 tracking_loss；xy RMSE 0.331 m、去趋势 0.220 m；返航保持 194 s 真值漂 0.33 m（原 `roundtrip_43` 0.97 m），横向修正脉冲仍存在（frac>0.1 0.28）。
  - `sonar_52`（enter 10 cm/exit 30 cm）：完成、0 tracking_loss，xy RMSE 0.100 m、去趋势 0.034 m、yaw 0.28°；保持 105 s 真值仅漂 0.075 m；1 次 fallback。
  - `roundtrip_45`（enter 10 cm/exit 30 cm）：完成、双锁存、0 loss、0 fallback；xy RMSE 0.343 m、去趋势 0.321 m；返航保持 198 s 真值漂 0.87 m。时间序列显示是 SVIn2 长保持估计漂约 0.3～0.4 m 越过 exit 后 pilot 发出 14 N 横向修正脉冲，把真值推走（不是水流）；`roundtrip_46` 因 Nav2 `empty_path` 提前 `nav_plan_hold` 未到第一目标，无效不统计。
  - 精度结论：单点正常任务已压到 xy RMSE 0.10 m、动态误差 0.034 m、保持 0.075 m；往返长保持仍受 SVIn2 长时慢漂 + 无 DVL/USBL 限制，需要从估计器/地图反馈融合层面继续压，而不是继续加大控制动作。
- 估计器/融合侧继续压（20261224）：
  - 离线拆源对比 `roundtrip_45`：原始 SVIn2 xy RMSE 0.287 m；`rtab_tf` 单独校正 0.064 m（长保持 0.060 m）；Echo pose graph 0.208 m（长保持 0.318 m）；unified 融合 0.21 m。Echo 回环在清水里精度明显弱于 RTAB，会把 RTAB 拉偏。
  - 修改 `map_frame_fusion.fuse_map_to_odom()`：`echo_weight == 0` 严格返回 RTAB-only（即使两源分歧也不选 Echo）；新增回归测试。Runner 对清水盲设/往返默认 `map_fusion_echo_weight=0.0`（Echo 仍参与地图与 RTAB 链接，只是不参与 pilot 地图反馈校正；显式 `--map-fusion-echo-weight` 可覆盖）。
  - `roundtrip_47`（RTAB-only 地图反馈）：完成、双锁存、0 tracking_loss、1 次 fallback；xy RMSE 0.259 m（`roundtrip_45` 0.343 m）、去趋势 0.247 m、校准 NEES 4.57、yaw 0.33°；返航保持 191 s 真值漂 0.62 m（`roundtrip_45` 0.87 m）。RTAB 单独精度仍受本轮自身回环/真值漂影响，但相对融合 Echo 已改善。
  - 进一步排查 `roundtrip_47`：`unified_map_tf` 的 step 门控（5 cm）把 RTAB 校正拒绝了 3100/5629 次，导致 `/stage3/live_tf` 从约 50% 起永久冻结在旧值 `[0.17,-0.099]`，而 RTAB 实际已到 `[-0.43,-0.15]`。修复：单帧尖峰仍拒绝，但连续 3 帧持续跳变即接受（不再永久冻结）；`echo_weight=0` 时即使 RTAB 被 source gate 拒绝也绝不回退 `echo_only`，保持上一个 RTAB 输出。新增回归测试。
  - `roundtrip_49/50` 受 `nav_plan_hold/empty_path` 或 Echo-only 泄漏影响，不作为精度结论；`roundtrip_49` 还确认了修复前 `echo_only` 会漏入 1733 次，已一并修掉。
- 结论：通用分配器已按数据驱动落地，控制器接口未因布局改变；姿态修复显著压低保持漂移。残余长保持漂移仍是视觉对 4 mm/s 慢漂不可观测 + 无 DVL/USBL 导致的估计问题；真机需接 DVL/USBL（或等效速度/位置基准）才能把保持误差稳定压到亚分米以下。

### 估计器融合门控与精度收口（20261224 深夜）

- `unified_map_tf` 修复：
  - RTAB-only 绝对 source gate 加持久性：默认 0.4 m 外单帧拒绝，连续 3 帧一致且 ≤2.0 m / 0.15 rad 才接受；避免长漂后 `live_tf` 永久冻结；单测覆盖。
  - step 门控：单帧尖峰拒绝、连续 3 帧持续跳变接受。
  - `echo_weight=0` 时绝不回退 `echo_only`，RTAB 无效保持上一次 RTAB 输出。
- pilot 地图反馈保护：`live_opti_acoustic_map_feedback.py` 单次校正上限从 1.0 m / 0.25 rad 收紧到 **0.5 m / 0.10 rad**（可用环境变量覆盖），超限丢弃并回退原始 SVIn2，防止大校正把位姿推出任务走廊。
- `roundtrip_56`（最新配置干净往返）：完成、双锁存、0 tracking_loss、0 fallback；xy RMSE **0.243 m**、去趋势 0.159 m、校准 NEES 4.05、yaw 0.86°；返航保持 198 s 真值漂 0.79 m。`unified_map_tf` 为纯 `rtab_only`，step 拒绝 0，source gate 拒绝 1905；无走廊越界。
- 说明：`roundtrip_49～55` 中有多轮因 `nav_plan_hold/empty_path`、`survey_corridor_exceeded` 或 Echo-only 泄漏无效，不计入精度；当前单点最好 `sonar_52` RMSE 0.100 m / 保持 0.075 m，往返最好 `roundtrip_56` RMSE 0.243 m。残余长保持 0.8 m 级漂移需 DVL/USBL 或更强估计器侧零速约束解决。

### SVIn2 零速约束（ZUPT）与声纳几何因子默认启用（20261224）

- 排查发现此前 SVIn2 实际几乎没用声纳：`STAGE2_SONAR_FACTOR count=1`（全程 1 个 Echo 测距因子），Echo/Omni 扫描只进 Echo pose graph/RTAB 建图；`B0_NATIVE_SONAR`（Echo+Omni 地图平面几何因子）默认未开。
- 改动：
  - 新增 `stage3/native_sonar/zupt_factor.hpp`：连续静止检测（IMU 低振动 + 相邻帧位姿变化小，避免匀速巡航误判）+ `ZeroVelocityError`（约束速度参数块为 0，σ 默认 0.01 m/s，可环境变量 `B0_ZUPT_SIGMA` 覆盖）；在 `Estimator::addStates()` 对静止帧速度块加零速因子；`stage3/native_sonar/build.py` 构建补丁固化，重编 `okvis-echo-omni/okvis_node`。
  - Runner Echo 主链路默认 `B0_ZUPT=1`；默认 `--sonar-factors on` 同时启用 Echo SonarError + Echo/Omni 地图平面几何因子（`B0_NATIVE_SONAR=1`，mask7，σ Echo 2 m / Omni 5 m），`--sonar-factors map` 仍为纯地图因子。
- 验证：
  - `sonar_57`：完成、0 fallback、0 loss；xy RMSE 0.081 m（之前 0.100）、去趋势 0.044 m、yaw 0.31°；ZUPT 800+ 因子、几何因子累计 2 万+；保持 100 s 真值漂 0.28 m。
  - `roundtrip_58`：完成、双锁存、0 fallback、0 loss；**返航保持 199.6 s 真值漂 0.109 m**（`roundtrip_56` 0.79 m）；ZUPT ~1600 因子、几何因子 3.4 万+；全程 xy RMSE 0.280 m、去趋势 0.192 m、NEES 5.47、yaw 0.43°。
- 说明：E 盘曾被当天保留 raw 写满导致 WSL B0 只读；已通过 Ubuntu-24.04 挂载 B0 vhdx 删除 2026-12-24 之前的 36 个 raw（释放 vhdx 内部 238 GB），再 `fstrim` + 管理员 diskpart compact 将 `E:\WSL\B0\ext4.vhdx` 从 508 GB 压到 **259 GB**，E 盘可用约 248 GB。`.local/run_echo_short_opts.sh` 现在在每轮结束后把 `evidence/phase3/<run>/raw` 移到 `/mnt/e/B0-raw/<run>` 并留软链，删除 E 上 raw 立即释放宿主空间；`sonar_59` 验证 `completed=true`、0 tracking_loss、`capture_complete=true`，raw 3.9 GB 已落在 E 盘。

### 第 3 项：3D planning volume / 深度剖面接入盲设导航（20261224）

- 参考开源架构：SVIn2（估计）、sonar-SLAM（声纳图/回环）、stereosonar_camera_mapping（声纳+相机体积地图与安全净空）、Blue（ROS2 水下自主控制分层）、jie_3d_nav（OctoMap 管理 + 3D 规划/跟踪 + Web）、OctoMap/UFOMap/Nvblox（3D 占据地图）；工程上采用“2D Nav2（XY）+ 3D planning volume 深度剖面（Z）+ 0.55 m CertifiedSpace 净空 + live slab 动态障碍”的 2.5D 方案，保留后续替换成 3D RRT*/OMPL/BIT* 的接口。
- 发现与修复：
  - 盲设底图原 margin=2 m 被主柱/箱体排除区压住，0.55 m 认证净空下无连通路径；将盲设默认 `--blind-goal-margin-m` 扩到 6 m，覆盖南侧绕行通道（实际路径约 13.27 m、y 最深约 -4.6 m）。
  - 新增 `write_blind_planning_volume()`：把盲设 2D free/no-go 先验挤出为 `local_ned` 3D planning volume（深度带 0.9～4.1 m，含 0.55 m 净空边界），随 run 保存到 `config_snapshot/blind_goal_planning_volume.npz`，并接入 `live_nav2_replanner --volume`（`--clearance-3d 0.55`、`--preferred-depth 2.1`、depth profile DP）。
  - 盲设默认导航净空对齐 0.55 m：`nav_robot_radius=0.55`、`nav_inflation_radius=0.65`、`nav_replanner_clearance=0.55`；不降低认证净空。
  - 新增单测 `test_blind_goal_planning_volume_has_certified_055_path`，验证起点 `(0,0,2.1)`/目标 `(7,-0.2,2.1)` 在 0.55 m CertifiedSpace 下连通且每段 `edge_free`。
- 验证 `sonar_60`：
  - 完成、0 tracking_loss、0 fallback；
  - 37 次导航路径全部 `depth_profile=true`，路径长度约 13.27 m，路径 z 约 2.13 m（map 发布为 -2.13）；
  - 到达 `[7.0,-0.2]`、深度 2.13 m 锁存并完成；raw 4.1 GB 落在 E 盘。


### 第 3 项补口：实测 3D planning volume、逐段 3D 认证与走廊扫测（20261224 下午）

- 补口前的问题（旧会话末尾）：
  - 单轮 `blind_plan_collect_01` 实测体 0.55 m 认证仅 2 体素（前视声纳垂直视场 1°，单深度只能切薄片）；
  - 旧 `plan_multi_04_omni` + collect 融合认证 2.6 万，但盲设起点 `(0,0)` 在盲区，走廊不覆盖盲设 0.55 m 路径；
  - 实际发布的路径只做了 2D safe_mask 检查，没有逐段 3D `CertifiedSpace.edge_free(0.55)` 验收。
- 改动：
  - `stage3/live_nav2_replanner.py`：
    - 新增 `certify_depth_profile()`：对发布路径逐段调用 `CertifiedSpace.edge_free(0.55)`；
    - 新增 `apply_depth_profile()`：剖面不通过逐段认证就拒绝（记 `depth_profile_rejected`，退回 2D 路径），`nav2_replan_ok` 增记 `depth_profile_3d_certified`、`depth_profile_uncertified_segments`；
    - `depth_profile()` DP 的状态转移增加逐段 `edge_free` 约束：只接受认证空间内的 3D 线段，避免“点安全但深度跳变穿过未认证体素”（先验体与实测体都能出认证剖面，184 点约 0.2 s）。
  - `stage3/run_b0_live_opti_acoustic.py`：
    - 修复 `write_blind_planning_volume()` NED y 原点半个体素偏移（原式多 `+0.5*res`；全格对照底图 5 格错位→0；旧快照导出 `.ot` 报 `coordinate is not a voxel center`，修正后可导出），新增 `test_blind_goal_planning_volume_aligns_with_base_grid`；
    - 新增 `--wide-blind-corridor` 扫测模式（沿盲设 0.55 m 路径 11 个站点分段扫测）。
  - `stage3/live_opti_acoustic_wide_survey.py`：走廊模式站点朝下一站（沿走廊看）+ ±0.25 rad 摆动 + 0.8 m 深度扫描（DWELL_S 7 s）；走廊深度下限放宽到 -1.25 m（深度扫描上浮过冲，`survey_03` 在 -0.90 触发 `survey_corridor_exceeded`）。
- 扫测与实测体积探索：
  - `survey_01`（标准宽域 + 分段 + 0.8 m 深度扫）：认证 1.44 万，但站点朝中心纹理看，自由空间刻在东/北侧，盲设路径覆盖 23/214（早期统计用错 y 符号，已修正为 NED 查表）；
  - `survey_02`（走廊站点 360° + 深度扫）：1 圈 16 s、深度周期 8 s 耦合 → 每方位只扫到一个深度（螺旋薄片），认证 1784，覆盖 0/214；
  - `survey_03`（沿走廊朝向 + 摆动 + 深度扫）：107 s 上浮过冲触走廊下限中止；
  - `survey_04`（同 survey_03 配置，放宽下限）：completed、0 tracking_loss/0 recovery，深度实际扫到 1.19–2.91 m（跨度 1.72 m）。native 3D 认证 16,160；`--no-return-range 4.0` FLS 融合后 23,080；实测体单独覆盖盲设路径 87/214（西侧竖段被 RTAB 清水伪占据点卡在 0.4–0.5 m 内，ROR/闭运算后 195/214 仍缺起点近场）。
- 候选实测规划体 `evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_04_measured_volume_01/`：
  - survey_04 的 native 3D + Echo 自由空间（`--no-return-range 4.0`）的占据层；
  - 占据做半径离群过滤（ROR r=0.25 m、k=60，滤清水伪占据；柱/箱区域保留为未知/阻挡）；
  - 自由空间保守闭运算 5 次；
  - 未观测的未知区域用先验 2D 自由底图补齐（起点近场是传感器盲区；**这是“实测 + 先验补盲区”的混合体，不是 100% 实测**）；
  - 结果：`CertifiedSpace(0.55)` 下起点 `(0,0)`、目标 `(7,-0.2)` 认证，固定 2.13 m 路径 12.83 m、逐段 `edge_free` 全通，盲设先验路径 214 采样点覆盖 214/214。
- 验证（均用 `--nav-volume` 指向上述实测规划体，其余同 `sonar_60` 命令）：
  - `sonar_61`（实测体 + 旧点安全 DP）：completed、0 loss、0 fallback、到点锁存 `[7.0,-0.2]`；前 10 次重规划因 6 段未认证被 `depth_profile_rejected`，机器人过西侧竖段后认证通过；
  - `sonar_62`（实测体 + 逐段认证 DP）：**completed、0 tracking_loss、0 recovery、到点锁存 `[7.0,-0.2]`；45/45 次重规划全部 `depth_profile=true`、`depth_profile_3d_certified=true`、`depth_profile_uncertified_segments=0`**；
  - `roundtrip_59`（实测体往返）：**completed、0 tracking_loss、0 recovery、双锁存（`[7.0,-0.2]` 后切回 `[0.03,-0.03]` 起点）、129/129 次重规划全部 `depth_profile_3d_certified=true`、0 未认证段**，Echo keyframes 493、selected_closures 343、RTAB links 33/33（failed 0）；
  - `sonar_63`（实测体 + `--moving-obstacle`）：completed、0 tracking_loss、0 recovery、到点锁存 `[7.0,-0.2]`；**76/76 次重规划全部 `depth_profile_3d_certified=true`、0 未认证段**；本轮移动障碍按场景轨迹（local x=2.0，y -1.28→0.05，12–19 s）穿过，未与盲设路径相交、无避让事件，仅作“带移动障碍的盲设闭环”冒烟，真实相交场景待后续。
- 测试：18 passed（`test_depth_profile_segments_must_stay_in_certified_space`、`test_depth_profile_uses_only_certified_transitions`、`test_wide_blind_corridor_survey_schedule`、`test_blind_goal_planning_volume_aligns_with_base_grid`）。
- 遗留：候选体未 100% 实测（起点近场盲区先验补齐）；动态障碍/live slab 下带深度剖面的盲设闭环及全 3D 规划器（RRT*/OMPL/BIT*）待后续。
