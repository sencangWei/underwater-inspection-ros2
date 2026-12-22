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
