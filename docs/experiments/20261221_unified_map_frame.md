# 20261221 Echo/RTAB/Nav2/规划统一 stage3_map frame

状态：completed
最后验证：2026-12-21

## 问题与假设

- 要验证的问题：把 Echo 姿态图修正、RTAB-Map、Nav2 在线规划、3D/2D 规划底图和 pilot 反馈统一到同一个 `stage3_map` frame，避免 Echo 修正只存在于独立的 `stage3_echo_map`，以及不同消费者拿到不同 pose。
- 假设：RTAB 与 Echo 都是在同一初始 odom gauge 下的 `map->odom` 修正估计；把两者融合成一个 canonical `stage3_map -> stage3_odom`，并只通过 `/stage3/live_tf` 发布，就能让 mapping、Nav2、规划与 pilot 使用同一 map pose；同时需要对 RTAB 跳变、Echo 未产生回环（identity）和两者分歧做过门限保护。

## Frame 拓扑

```text
stage3_map (RTAB / planning / Nav2 底图 / Echo 修正共同目标 frame)
  -> stage3_odom  (canonical map->odom，唯一发布在 /stage3/live_tf)
      -> stage3_base_link (cloud_inputs 原样发布 odom->base)

RTAB 输入:   stage3_map -> stage3_odom  发布到 /stage3/rtab_tf（仅给融合节点）
Echo 输入:   stage3_map -> stage3_odom  发布到 /stage3/echo_pose_graph/map_to_odom
融合输出:    stage3_map -> stage3_odom  发布到 /stage3/live_tf
```

- RTAB-Map 的 `map_frame_id` 仍是 `stage3_map`，其 `/stage3/map/cloud_map`、`/stage3/map/octomap_grid`、`/stage3/map/octomap_full` 和由它导出的 planning volume/安全底图都保持在 `stage3_map`；
- Echo 姿态图节点改为发布 `stage3_map -> stage3_odom`（不再发布 `stage3_echo_map`），但只发到独立修正话题，不直接进入 `/stage3/live_tf`；
- `src/b0/adapters/ros2/unified_map_tf_node.py` 订阅上述两个修正源，输出唯一的 `stage3_map -> stage3_odom` 到 `/stage3/live_tf`；
- `live_opti_acoustic_cloud.py`（融合声纳点云）、`live_nav2_replanner.py`（Nav2 在线规划）、`live_opti_acoustic_nav_route.py`（路径跟踪）和 `live_opti_acoustic_map_feedback.py`（pilot admitted pose）都直接读取 `/stage3/live_tf` 的 canonical `stage3_map -> stage3_odom`，不再各自选择 RTAB 或 Echo 修正。

## 融合规则

实现：`src/b0/localization/map_frame_fusion.py`（纯 SE2 融合）、`src/b0/adapters/ros2/unified_map_tf_node.py`（ROS 2 适配器）。

- 两个输入都按“同一 map->odom 估计”处理，不做级联相乘；
- 两者都在门限内时：xy/yaw 以 `echo_weight=0.5` 加权平均，z 和 roll/pitch 保留 RTAB 值（Echo 目前只修正 2D x/y/yaw）；
- Echo 在产生首个非单位回环修正前不参与融合（避免 Echo 尚无回环时把 RTAB 修正稀释一半）；Echo 超过 1.5 s 未更新则回退 RTAB；
- 源合理性门限：单源修正超过 0.4 m 或 0.05 rad（约 2.9°）时丢弃该源；
- RTAB 单步跳变门限：相邻 RTAB 输入平移步进 > 0.05 m 或航向步进 > 0.03 rad（约 1.7°）时拒绝该跳变并保持上一接受值，防止 RTAB 瞬时坏值把统一 TF 拉飞；
- 两源分歧门限：平移 > 0.15 m 或航向 > 0.03 rad 时，不平均，改为选择相对初始 map/odom 重合点更保守（修正幅值更小）的那个源；
- 启动器：`--echo-pose-graph` 会同时启动 Echo 节点、统一 TF 节点，并把 RTAB 的 TF 重映射到 `/stage3/rtab_tf`；`--echo-pose-graph-feedback` 在统一 TF 上启用 pilot 反馈；`--map-fusion-echo-weight` 可调 Echo 权重（默认 0.5）。

## 实验条件

- 分支：`feat/b0-echo-omniscan3d-sonar`；基线提交 `6844e6f`；
- 短程 Nav2/规划验证：`evidence/phase3/B0_live_opti_echo_omniscan3d_unified_nav_03`，原速 1×，`--nav-online --nav-online-period 2.0 --nav-no-live-overlay --echo-pose-graph-feedback`；底图和路径为 `wide_04` 的 2D `stage3_map` 底图/路径，并传入 `wide_04` 3D planning volume；
- 长程宽域记录：`evidence/phase3/B0_live_opti_echo_omniscan3d_unified_02`（completed=true），用离线 replay 脚本按当前融合规则重新评分；
- 真值只用于离线评分，在线节点不读取真值；
- 评分使用 raw 前 120 s 拟合的同一个对齐变换，避免分别对齐造成误差归因偏差。

## 结果

### 1. 最新代码短程 Nav2/规划实跑（completed=true）

运行 `B0_live_opti_echo_omniscan3d_unified_nav_03`：

- `completed=true`，`capture_complete=true`，5 次 `tracking_loss` 全部恢复；
- Echo producer 507 帧，节点收到 507 帧；Echo 关键帧 93、选中回环 6、优化 6、修正发布 92、门限拒绝 0、解码错误 0；
- 统一 TF 节点收到 989 条 RTAB TF、92 条 Echo TF，发布 989 次：RTAB-only 899 次、fused 90 次；`rtab_step_rejections=0`、`source_gate_rejections=0`、`stale_echo_publishes=3`；最大两源差异 0.047976 m / 0.000076 rad；
- Nav2 在线：33 次 `ComputePathToPose` 发送、33 次 accepted、29 次 SUCCEEDED、4 次失败；pilot 收到 26 次 `/stage3/nav/plan_path` 更新并任务完成；
- pilot 反馈 trace 95 行，其中 66 行实际改变了 admitted pose（最大修正为 cm 级）；确认统一 map pose 进入 pilot。

录包评分（414 个 odom 样本）：

| 指标 | raw | 统一 stage3_map 修正后 |
|---|---:|---:|
| xy RMSE | 2.210 cm | 2.500 cm |
| xy max | 5.041 cm | 5.041 cm |
| 末端 xy | 2.238 cm | 2.916 cm |
| 航向 RMSE | 0.548° | 0.547° |
| 末端航向 | 0.451° | 0.449° |

离线 replay 的最新融合结果与在线 `live_unified` 完全一致（说明节点实现与纯融合模型一致）。该短程原始漂移本来就很小，融合带来的变化主要是把 Echo 修正纳入同一 frame，不是精度大幅提升。

### 2. 长程宽域记录的离线重放（`unified_02`，completed=true）

使用最新“跳变门限 + 分歧门控”规则对已录长程宽域包重放（2151 个 odom 样本）：

| 组别 | xy RMSE | xy max | 末端 xy | yaw RMSE | yaw max | 末端 yaw |
|---|---:|---:|---:|---:|---:|---:|
| raw | 8.803 cm | 17.887 cm | 17.481 cm | 0.623° | 1.022° | 1.003° |
| RTAB only | 8.566 cm | 32.785 cm | 10.126 cm | 1.931° | 5.958° | 0.293° |
| Echo only | 6.379 cm | 12.771 cm | 11.310 cm | 0.577° | 0.866° | 0.847° |
| live unified（旧节点） | 7.992 cm | 32.785 cm | 5.163 cm | 1.638° | 5.958° | 0.277° |
| **最新融合模拟** | **7.858 cm** | **19.283 cm** | **15.068 cm** | **0.613°** | **1.270°** | **0.925°** |

说明：
- 旧节点在该轮遇到 RTAB 约 0.48 m / 5.1° 的坏修正，被旧版 fallback 直接采用，导致 `live_unified` 出现 32.8 cm / 5.96° 的异常；最新源门限和 RTAB 跳变门限在离线重放中把该坏段拒掉（1706 个 RTAB 事件触发跳变保持），最大误差回落到 19.3 cm / 1.27°，末端 xy 比 raw 改善约 2.4 cm；
- 最新融合在该轮对 raw 的 xy RMSE 有约 0.9 cm 改善、航向 RMSE 基本持平，但 xy max 略高于 raw（19.3 vs 17.9 cm），不是全面精度提升；
- 这说明统一 frame 已经能阻止坏 RTAB 修正污染 Nav2/规划/反馈，但还需要更多稳定宽域重复验证和更可靠的 RTAB 门控。

### 3. 其他尝试记录

- `B0_live_opti_echo_omniscan3d_unified_nav_02`（旧融合规则）：`completed=true`，44 次 tracking_loss 全部恢复；离线重放最新规则：raw xy RMSE 2.855 → 2.822 cm、末端 2.230 → 0.409 cm，RTAB 跳变门限拒绝 85 次（旧节点 live_unified 曾达到 3.805 cm / 1.867°）；
- 宽域运行 `unified_01/03/04/05/06` 中，`unified_02` 完成，其余因仿真 `tracking_loss` 收尾无法恢复或 `survey_clock_watchdog` 中止；这些轮不作为完成验收，只保留证明统一节点/话题/门控正常工作的现场日志；短程 `unified_nav_01` 也因最终 tracking loss 未恢复失败。

### 4. 后续 3 组宽域重复 A/B（2026-12-21）

- 稳定 GPU 环境后完成 1 轮基线（`uf_baseline_07`，completed=true，44 次 tracking_loss 恢复）和 3 组完整宽域配对 A/B（default vs `--echo-pose-graph-feedback`），详细表见 `docs/experiments/20261221_unified_frame_ab_repeats.md`；
- 3 组 unified 均 completed=true，Echo 回环 132/144/151 条，统一 TF fused 1577/1572/1633 次，源门限拒绝 0 次，RTAB 单步跳变门限分别挡住 555/1038/600 次；
- 同一 run 内 mapcorr − raw 的 xy RMSE：default **+1.24 ± 0.44 cm**（修正反而变差），unified **−1.52 ± 0.66 cm**；unified 相对 default 的配对修正收益 **−2.77 ± 0.66 cm**；
- 默认 RTAB 在 3 组都产生 2.6°～2.8° 航向尖峰；unified 航向基本保持 raw（+0.036 ± 0.083°），xy max 相对 raw 为 −2.67 ± 1.00 cm；
- 失败轮（Stonefish -11、watchdog、tracking_loss 超时）单独记录在实验报告中，不纳入统计。

## 结论

- 是否采纳：**采纳为显式开启的统一 frame 实现；`--echo-pose-graph` 现在表示统一 `stage3_map` 模式，不再是隔离 shadow 帧；`--echo-pose-graph-feedback` 继续默认关闭。**
- 原因：RTAB、Echo、mapping cloud、Nav2 replanner、规划底图/路径和 pilot 反馈现在共享一个 `stage3_map -> stage3_odom` canonical TF；最新代码的短程 Nav2/规划闭环完成，节点输出与纯融合重放一致；长程记录重放证明门控能阻止 RTAB 异常修正。
- 对默认配置/安全合同的影响：默认不开启 Echo 统一模式；开启后 pilot 反馈仍经过 1.0 m / 0.25 rad 门限；250 ms 反馈年龄、速度 sigma、净空和速度限制均未修改。

## 局限与失败记录

- 当前是 **TF/修正级统一**，不是把 Echo 回环直接写进 RTAB-Map 图或 SVIn2/Ceres 因子；RTAB 已建的地图点云/OctoMap 不会因 Echo 修正重新变形，底图和规划体仍使用 `stage3_map` 里已有的 RTAB 坐标；
- RTAB 跳变门限采用“保持上一接受值”，如果 RTAB 合法地发生持续大于 0.05 m / 0.03 rad 的一次性阶跃，会一直被挡住，需要后续做更智能的持续性/一致性判定；
- Echo 未出回环前不参与融合，短程或无回环路段统一 TF 等于 RTAB；
- 只融合 2D x/y/yaw，z 与 roll/pitch 仍直接来自 RTAB，尚未融合深度漂移；
- 宽域长跑多次被仿真 `tracking_loss` / `survey_clock_watchdog` 中断，重复宽域 A/B 和多轮完成样本仍不足；
- 融合权重 0.5 和门限基于现有两轮宽域/两轮短程数据选择，存在过拟合单批路线的风险。
- 2026-12-22 已基于新布局完整地图完成 planning volume 与动态 Nav2 闭环，详见 `docs/experiments/20261222_new_layout_planning_dynamic_nav.md`。

## 复现

```bash
# 短程 Nav2/规划统一 frame（原速 1×）
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_unified_nav_03 223 \
  --nav-online --nav-online-period 2.0 --nav-no-live-overlay \
  --nav-base-map evidence/phase3/B0_live_opti_wide_04/nav2_base/stitched_octomap_grid.npz \
  --nav-path evidence/phase3/B0_live_opti_wide_04/nav2_probe_wide3d_b/result.json \
  --nav-volume evidence/phase3/B0_live_opti_wide_04_native3d/native_map/planning_volume.npz \
  --nav-replanner-clearance 0.30 --echo-pose-graph-feedback

# 离线评分（live canonical TF）
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 \
  rov-b0:175 bash .local/stage4_paper_run.sh \
  python3 experiments/replays/score_echo_pose_graph_live.py \
  --run evidence/phase3/B0_live_opti_echo_omniscan3d_unified_nav_03 \
  --summary evidence/phase4/echo_pose_graph_unified_nav_live_validation_20261221.json

# 离线重放最新融合规则（raw / RTAB / Echo / live unified / latest fused）
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 \
  rov-b0:175 bash .local/stage4_paper_run.sh \
  python3 experiments/replays/score_unified_map_frame_replay.py \
  --run evidence/phase3/B0_live_opti_echo_omniscan3d_unified_02 \
  --summary evidence/phase4/echo_pose_graph_unified_wide_replay_20261221.json
```

## 证据路径

- 最新统一 frame 短程实跑：`evidence/phase3/B0_live_opti_echo_omniscan3d_unified_nav_03`
- 短程 live 评分：`evidence/phase4/echo_pose_graph_unified_nav_live_validation_20261221.json`
- 短程融合重放：`evidence/phase4/echo_pose_graph_unified_nav_live_replay_20261221.json`
- 长程宽域融合重放：`evidence/phase4/echo_pose_graph_unified_wide_replay_20261221.json`
- 长程原始运行（completed=true）：`evidence/phase3/B0_live_opti_echo_omniscan3d_unified_02`
- 核心代码：`src/b0/localization/map_frame_fusion.py`、`src/b0/adapters/ros2/unified_map_tf_node.py`、`src/b0/adapters/ros2/echo_pose_graph_node.py`
- 启动与反馈：`stage3/run_b0_live_rtabmap.py`、`stage3/run_b0_live_opti_acoustic.py`、`stage3/live_opti_acoustic_map_feedback.py`
- 单元测试：`tests/b0/test_map_frame_fusion.py`、`tests/b0/test_unified_map_tf_node.py`、`tests/b0/test_echo_pose_graph_node.py`、`tests/b0/test_echo_pose_graph.py`、`tests/stage3/test_live_opti_acoustic_map_feedback.py`
