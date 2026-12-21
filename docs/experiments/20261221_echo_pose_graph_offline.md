# 20261221 Echo 关键帧姿态图离线回环原型

状态：completed
最后验证：2026-12-21

## 问题与假设

- 要验证的问题：宽域 Echo 轨迹的漂移和末端航向能否用关键帧声纳扫描匹配 + SE(2) 姿态图回环压下来。
- 假设：Echo 前视波束虽然扇区有限，但关键帧点-线 ICP 能提供比原始里程计相对位姿更准的回环平移约束；航向仍以 SVIn2 相对位姿为主，回环只给低权重或不用航向约束，避免扫描匹配航向噪声把整体航向带偏。
- 真值只用于离线评分和诊断，不进入匹配、回环筛选或姿态图求解。

## 对比配置

| 组别 | 配置/开关 | 改动变量 |
|---|---|---|
| A：raw_keyframe | 使用 `/stage3/provisional/odometry` 的关键帧原始位姿 | 无姿态图 |
| B：optimized_keyframe | 在 A 上加入 Echo 关键帧回环和 SE(2) 姿态图 | 只增加回环约束与姿态图优化 |
| C：online_causal | 模拟在线节点按扫描顺序逐帧输入，只用当前及历史关键帧做回环和姿态图，并在回环时更新 `map→odom` | 因果在线处理，不是未来全局优化 |

真值评分时，三组统一使用 raw 轨迹前 120 s 拟合出的同一个相似变换对齐，不再各自单独对齐；否则姿态图改变前段形状时，单独对齐会掩盖或夸大误差变化，尤其会夸大航向改善。

## 实验条件

- 分支/基线：`feat/b0-echo-omniscan3d-sonar`；本轮代码基线 `ed99166`，本实验在后续在线集成提交中更新；
- 数据：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01/raw/raw_0.db3`；
- 传感器：Stonefish Echo 256 束、水平 120°，原速 1×，关键帧 stride = 5 帧扫描；
- 点云门限：range 0.7–10 m，intensity ≥ 30，2D body 点体素降采样 0.03 m；
- 回环候选：raw 位置半径 0.8 m、时间间隔 ≥ 25 s、航向差 ≤ 75°；每个源关键帧最多保留 1 条最佳回环；
- 姿态图：里程计边 sigma xy = 0.005 m / yaw = 0.0005 rad；回环边 sigma xy = 0.10 m；`use_loop_yaw=false`，即回环测量只约束平移，不用噪声更大的 ICP 航向；回环仍用 ICP 航向一致性门限筛选候选；回环 Huber 稳健核；
- 在线因果模式：`map→odom` 修正 = 当前优化位姿乘 raw 位姿逆，修正上限 0.5 m / 0.25 rad；没有回环前修正为单位变换。

## 指标与结果

- 原始 Echo 扫描：**2308**；
- 关键帧：**461**，关键帧点数中位数 **135**；
- 回环候选对：**2919**；通过回环几何/ICP 验证的原始匹配：**1713**；最终每源关键帧保留回环边：**150**；
- 离线姿态图相对 raw 的位姿修正：平移均值 0.0402 m、最大 0.0964 m，航向最大 0.3151°。

| 组别 | 指标 | 结果 | 备注 |
|---|---|---:|---|
| A：raw_keyframe | xy RMSE | 6.126 cm | 461 个关键帧 |
| A：raw_keyframe | xy max / end | 10.355 / 7.961 cm | |
| A：raw_keyframe | yaw RMSE / end | 0.308° / 0.467° | |
| B：optimized_keyframe | xy RMSE | **3.551 cm** | 比 raw 降低约 42.0% |
| B：optimized_keyframe | xy max / end | **7.599 / 2.865 cm** | 末端比 raw 降低约 64.0% |
| B：optimized_keyframe | yaw RMSE / end | 0.297° / **0.152°** | 航向 RMSE 基本持平，末端改善 |
| C：online_causal_keyframe | xy RMSE | **4.034 cm** | 只使用历史信息 |
| C：online_causal_keyframe | xy max / end | 10.225 / **2.865 cm** | 早段误差无法被后段回环修正 |
| C：online_causal_keyframe | yaw RMSE / end | 0.292° / **0.152°** | |
| C：online_causal_keyframe | 回环/优化次数 | 150 / 150 | 与离线选中的回环完全一致 |
| C：online_causal_keyframe | map→odom 最大修正 | 平移 0.0957 m / 航向 0.315° | 未触发 0.5 m / 0.25 rad 门限 |
| C：online_causal_keyframe | 单步耗时 P50/P95/max | 0.003 / 56.7 / 101.0 ms | 仅统计每帧跟踪更新，全录包共 11.5 s |

离线真值诊断（只用于验证回环质量）：

| 项目 | xy 中位数 / P90 | yaw 中位数 / P90 |
|---|---:|---:|
| 回环 ICP 测量相对真值 | 3.87 / 7.576 cm | 0.427° / 1.368° |
| 回环 raw 相对位姿相对真值 | 9.059 / 11.606 cm | 0.720° / 0.894° |
| 里程计相邻关键帧边相对真值 | 0.189 / 0.404 cm | 0.0036° / 0.0155° |

观察：
- 回环 ICP 的平移相对误差中位数从 9.06 cm 降到 3.87 cm，适合做回环平移约束；
- 回环 ICP 航向 P90 达 1.37°，比 raw 相对航向的 0.89° 更差；把回环航向当强因子会拖坏整体航向，因此默认不把回环航向加入姿态图，只保留它作为候选筛选门限；
- 统一对齐后，离线/在线姿态图的收益主要是位置（尤其末端误差）和末端航向；之前版本分别对齐得到的“航向大幅改善”包含对齐变换差异，已在本报告和证据中修正；
- 在线因果模式下，回环集中在中后段（第一个回环在关键帧 305），早段误差保持不变，因此最大误差没有离线全局优化低；这是因果在线修正的正常特性。

## 结论

- 是否采纳：**采纳为离线验证通过并可在线上隔离发布的 map→odom 修正原型；在线默认反馈仍保持关闭。**
- 原因：在统一对齐下，位置 RMSE、最大误差和末端误差明显下降；取消不可靠的回环航向约束后，航向 RMSE 不再变差，末端航向改善；在线因果轨迹在相同回环集合下接近离线结果。
- 对默认配置/安全合同的影响：没有改变任何在线默认开关、安全合同或 250 ms 反馈约束；线上节点只发布独立的 `stage3_echo_map -> stage3_odom` 纠正，需要显式开启反馈才会进入 pilot。

## 局限与失败记录

- 只有一条 `underbody_01` 录包，回环主要出现在后段；还没有在 `wide_*`、`svin2_scan_*` 或长跑录包上重复验证；
- 真值只用于离线评分，但参数选择参考了该录包的误差统计，存在过拟合单条路线的风险；
- 回环 ICP 航向 P90 约 1.37°，当前默认不使用回环航向；如果以后需要强航向回环，应加双向匹配/连续帧一致性验证；
- 尚未接入在线 SVIn2/Ceres 因子，也还没把 Echo 修正和 RTAB-Map 地图合并到同一个全局地图；
- 只使用 Echo；Omni port/stbd、压力、视觉和 IMU 尚未迁移到同一 contracts/姿态图接口；
- 该脚本是离线 replay/诊断脚本，不是生产定位代码；生产核心在 `src/b0/localization/echo_pose_graph.py`，在线 ROS 适配器在 `src/b0/adapters/ros2/echo_pose_graph_node.py`；
- 在线宽域 shadow/feedback 验证见 `docs/experiments/20261221_echo_pose_graph_online.md`。

## 复现

```bash
# 在 B0 仓库根目录，容器内运行离线 replay（同时输出离线与在线因果回放）
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 \
  rov-b0:175 bash .local/stage4_paper_run.sh \
  python3 experiments/replays/echo_pose_graph_replay.py \
  --summary evidence/phase4/echo_pose_graph_offline_20261221.json

# 单元测试
PYTHONPATH=src python3 -m pytest -q tests/b0
```

## 证据路径

- 汇总 JSON：`evidence/phase4/echo_pose_graph_offline_20261221.json`
- 核心模块：`src/b0/localization/echo_pose_graph.py`
- 在线 ROS 适配器：`src/b0/adapters/ros2/echo_pose_graph_node.py`
- replay 脚本：`experiments/replays/echo_pose_graph_replay.py`
- 单元测试：`tests/b0/test_echo_pose_graph.py`、`tests/b0/test_echo_pose_graph_node.py`
- 原始录包：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01/raw`（本轮保留）
