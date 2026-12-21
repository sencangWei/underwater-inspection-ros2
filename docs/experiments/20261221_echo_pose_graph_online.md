# 20261221 Echo 姿态图在线 map→odom 修正验证

状态：completed（历史记录：后续已升级为统一 `stage3_map` frame，见 `docs/experiments/20261221_unified_map_frame.md`）
最后验证：2026-12-21

> 说明：本报告记录最初的隔离 `stage3_echo_map` shadow/feedback 验证；后续当前实现已改为统一 `stage3_map` frame，`--echo-pose-graph` 的含义和 RTAB TF 路由以 `20261221_unified_map_frame.md` 为准。

## 问题与假设

- 要验证的问题：离线验证通过的 Echo 关键帧姿态图能否作为在线服务运行，并在真实 B0 宽域仿真中发布 `map→odom` 修正；把修正反馈给 pilot 后，任务仍能完成且安全/控制链路不中断。
- 假设：因果在线 tracker 只使用当前及历史关键帧，回环时更新 `map→odom`；节点用独立 frame `stage3_echo_map → stage3_odom`，不改 RTAB-Map 默认 TF；显式 `--echo-pose-graph-feedback` 才把修正施加到 pilot 的 admitted pose。
- 真值只用于离线评分，不进入在线节点。

## 对比配置

| 组别 | 配置/开关 | 改动变量 |
|---|---|---|
| A：shadow | `--wide-survey --echo-pose-graph` | 只运行在线姿态图并发布修正，不改控制 |
| B：feedback | `--wide-survey --echo-pose-graph-feedback` | 在 A 基础上把 Echo `map→odom` 修正施加到 pilot admitted pose |

两组均为宽域巡检、原速 1×、`echo_omniscan3d`、`--sonar-factors on`、工业 IMU、calibrated 协方差、`--octomap-raytracing`、`--record-truth`。由于仿真单轮不可复现，两组的 tracking_loss 和 raw 漂移不同，不是严格的精度配对 A/B；本轮主要验证在线链路和反馈生效。

## 在线实现

- `src/b0/localization/echo_pose_graph.py` 新增 `EchoPoseGraphOnline`：关键帧 stride 5、只向历史关键帧搜索回环、接受回环时对当前及历史图做 SE(2) 优化并输出 `map→odom` 修正；没有回环前输出单位变换。
- `src/b0/adapters/ros2/echo_pose_graph_node.py`：订阅 `/b0/sensors/sonar/echo/scan`（标准 `b0_msgs/SonarScan`）和 `/stage3/provisional/odometry`；用 odom 插值/等待缓冲对齐扫描时间戳；在 `/stage3/echo_pose_graph/map_to_odom` 发布 `tf2_msgs/TFMessage`，frame 为 `stage3_echo_map → stage3_odom`；修正超出 0.5 m / 0.25 rad 时拒绝发布并记录 `gate_rejections`。
- `stage3/run_b0_live_opti_acoustic.py`：新增 `--echo-pose-graph` 和 `--echo-pose-graph-feedback`（后者隐含前者，与 `--rtab-pose-feedback` 互斥）；自动启动标准话题 Echo producer；把修正话题加入录包；节点 trace/summary 写运行目录；`--echo-pose-graph-feedback` 给 pilot 注入 `STAGE3_LIVE_MAP_FEEDBACK=1`、`STAGE3_ECHO_MAP_FEEDBACK=1` 和反馈 trace 环境变量。
- `stage3/live_opti_acoustic_map_feedback.py`：默认仍读取 RTAB-Map `stage3_map → stage3_odom`；设置 `STAGE3_ECHO_MAP_FEEDBACK=1` 时改读 `/stage3/echo_pose_graph/map_to_odom` 的 `stage3_echo_map → stage3_odom`，并在 NED 转换后施加到 pilot pose；增加可选的反馈 trace（每 0.5 s 最多一行）。

## 实验条件

- 分支：`feat/b0-echo-omniscan3d-sonar`；基线提交 `ed99166`，本功能后续提交；
- 运行 A：`evidence/phase3/B0_live_opti_echo_omniscan3d_posegraph_shadow_01`（domain 226）；
- 运行 B：`evidence/phase3/B0_live_opti_echo_omniscan3d_posegraph_feedback_01`（domain 227）；
- 场景/路线：宽域多目标巡检（约 231 s 任务）；每个运行保留 `raw/raw_0.db3`、`echo_pose_graph_summary.json`、`echo_pose_graph.jsonl`、`config_snapshot/`。

## 指标与结果

### A：在线 shadow 运行

- 整轮 `completed=true`、`capture_complete=true`，65 次 `tracking_loss` 全部恢复；标准话题 producer 发布 **2425** 帧，在线节点收到 **2425** 帧，解码错误 0、时间戳回归 0；
- odom 样本 2284，缺位姿 22 帧（0.9%），pending 丢帧 0；节点关键帧 479，回环候选 3290，通过 ICP 验证 1659，最终回环 138，优化 138 次；修正发布 478 次（与录包 TF 消息 478 条、trace 478 行一致），门限拒绝 0；
- 修正幅值：最大平移 **0.1004 m**、最大航向 **0.307°**；相邻关键帧修正变化最大 **0.0119 m / 0.024°**；节点单步耗时 P95 **56.97 ms**、最大 **117.57 ms**（每 5 帧关键帧更新一次）；
- 离线用录包中的 `/stage3/echo_pose_graph/map_to_odom` 施加到 provisional odometry，并按 raw 前 120 s 统一对齐评分（2241 个 odom 样本）：

| 指标 | raw odometry | Echo map 修正后 | 变化 |
|---|---:|---:|---:|
| xy RMSE | 5.875 cm | **4.666 cm** | -20.6% |
| xy 最大误差 | 10.287 cm | **8.788 cm** | -14.6% |
| 末端 xy 误差 | 10.076 cm | **3.104 cm** | -69.2% |
| 航向 RMSE | 0.565° | **0.519°** | 小幅改善 |
| 末端航向误差 | 1.044° | **0.736°** | -29.5% |

- 对同一录包再跑离线 replay：离线/在线因果评估均 `passed=true`；离线 xy RMSE 5.791→3.922 cm、末端 9.444→3.978 cm，在线因果 xy RMSE 5.791→4.631 cm、末端 9.444→3.978 cm。在线节点与回放的关键帧数（479 vs 467）差异来自节点启动早于 task_started 并包含任务前后额外扫描，导致 stride 分组边界不同，不改变结论。

### B：在线反馈运行

- 整轮 `completed=true`、`capture_complete=true`，51 次 `tracking_loss` 全部恢复；producer 发布 2393 帧，节点收到 2393 帧，解码错误 0、时间戳回归 0；
- 节点关键帧 472，回环候选 2966，通过 ICP 验证 115，最终回环 51，优化 51 次；修正发布 472 次，门限拒绝 0；缺位姿 27 帧，单步耗时 P95 36.78 ms、最大 100.18 ms；
- 修正幅值：最新修正 `[-0.07977, 0.04873, -0.00127]`（FLU m/m/rad）；反馈 trace 共 464 行，其中 140 行实际改变了 pilot pose，最大修正平移 **0.1009 m**，确认反馈链路生效；
- 本轮 raw 漂移更大（xy RMSE 11.899 cm、末端 20.763 cm），因此超过 0.12 m 回环修正门限的候选更多，最终只保留 51 条回环；用录包 TF 统一对齐评分（2219 个 odom 样本）：

| 指标 | raw odometry | Echo map 修正后 | 变化 |
|---|---:|---:|---:|
| xy RMSE | 11.899 cm | **8.843 cm** | -25.7% |
| xy 最大误差 | 20.828 cm | **17.800 cm** | -14.5% |
| 末端 xy 误差 | 20.763 cm | **11.464 cm** | -44.8% |
| 航向 RMSE | 0.676° | **0.670°** | 基本持平 |
| 末端航向误差 | 1.050° | **0.977°** | 小幅改善 |

## 结论

- 是否采纳：**采纳为隔离的在线 Echo `map→odom` 修正服务；shadow/feedback 两个开关默认关闭，不改变现有默认链路和安全合同。**
- 原因：在线节点在宽域原速运行中稳定接收全部标准 Echo 帧、发布 478/472 条修正且无解码/时间戳/门限错误；shadow 与 feedback 两轮均完成且 tracking_loss 全部恢复；反馈 trace 证明修正实际进入 pilot；录包评分显示两轮位置误差（尤其末端）均下降，航向不劣化或小幅改善。
- 局限：只有单轮 shadow 和单轮 feedback，且两轮 raw 漂移和 tracking_loss 不同，不能作为严格配对精度 A/B；尚未做多组重复宽域 A/B，也还没有把 Echo 修正与 RTAB-Map 地图合并到同一个全局 frame，或接入 SVIn2/Ceres 因子；修正只作用于 pilot admitted pose，尚未接入 Nav2/规划器/建图融合。

## 复现

```bash
# 宽域 shadow：只启动在线节点并发布隔离 map->odom
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_posegraph_shadow_01 226 \
  --wide-survey --echo-pose-graph

# 宽域 feedback：把 Echo 修正反馈到 pilot admitted pose（不能与 --rtab-pose-feedback 同时用）
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_posegraph_feedback_01 227 \
  --wide-survey --echo-pose-graph-feedback

# 离线评分（容器内，传入实际运行目录）
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 \
  rov-b0:175 bash .local/stage4_paper_run.sh \
  python3 experiments/replays/score_echo_pose_graph_live.py \
  --run evidence/phase3/B0_live_opti_echo_omniscan3d_posegraph_shadow_01 \
  --summary evidence/phase4/echo_pose_graph_live_shadow_validation_20261221.json
```

## 证据路径

- Shadow 校验摘要：`evidence/phase4/echo_pose_graph_live_shadow_validation_20261221.json`
- Shadow 离线回放：`evidence/phase4/echo_pose_graph_live_shadow_replay_20261221.json`
- Feedback 校验摘要：`evidence/phase4/echo_pose_graph_live_feedback_validation_20261221.json`
- Feedback 离线回放：`evidence/phase4/echo_pose_graph_live_feedback_replay_20261221.json`
- 运行目录（保留）：`evidence/phase3/B0_live_opti_echo_omniscan3d_posegraph_shadow_01`、`evidence/phase3/B0_live_opti_echo_omniscan3d_posegraph_feedback_01`
- 单元测试：`tests/b0/test_echo_pose_graph.py`、`tests/b0/test_echo_pose_graph_node.py`、`stage3/tests/test_live_opti_acoustic_map_feedback.py`
- 代码：`src/b0/localization/echo_pose_graph.py`、`src/b0/adapters/ros2/echo_pose_graph_node.py`、`stage3/live_opti_acoustic_map_feedback.py`、`stage3/run_b0_live_opti_acoustic.py`
