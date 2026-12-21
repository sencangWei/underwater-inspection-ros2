# 20261221 Echo 关键帧姿态图离线回环原型

状态：completed
最后验证：2026-12-21

## 问题与假设

- 要验证的问题：宽域 Echo 轨迹的漂移和末端航向能否用关键帧声纳扫描匹配 + SE(2) 姿态图回环压下来。
- 假设：Echo 前视波束虽然扇区有限，但关键帧点-线 ICP 能提供比原始里程计相对位姿更准的回环平移约束；航向仍以 SVIn2 相对位姿为主，回环只给低权重航向约束，避免扫描匹配航向噪声把整体航向带偏。
- 真值 只用于离线评分和诊断，不进入匹配、回环筛选或姿态图求解。

## 对比配置

| 组别 | 配置/开关 | 改动变量 |
|---|---|---|
| A：raw_keyframe | 使用 `/stage3/provisional/odometry` 的关键帧原始位姿 | 无姿态图 |
| B：optimized_keyframe | 在 A 上加入 Echo 关键帧回环和 SE(2) 姿态图 | 只增加回环约束与姿态图优化 |

两组使用同一批 Echo 扫描和同一批关键帧，只改变是否进行姿态图优化。

## 实验条件

- 分支/基线：`feat/b0-echo-omniscan3d-sonar`，实验前提交 `6668191`；
- 数据：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01/raw/raw_0.db3`；
- 传感器：Stonefish Echo 256 束、水平 120°，原速 1×，键帧 stride = 5 帧扫描；
- 点云门限：range 0.7–10 m，intensity ≥ 30，2D body 点体素降采样 0.03 m；
- 回环候选：raw 位置半径 0.8 m、时间间隔 ≥ 25 s、航向差 ≤ 75°；每个源关键帧最多保留 1 条最佳回环；
- 姿态图：里程计边 sigma xy = 0.005 m / yaw = 0.0005 rad，回环边 sigma xy = 0.035 m / yaw = 0.04 rad，回环 Huber 稳健核；
- 评分：把 stage3 provisional 位姿 xy 转成 truth 的 NED 方向（`[x, -y]`、yaw 取反），用前 120 s 做相似变换对齐后计算位置/航向误差；真值仅用于离线评分。

## 指标与结果

- 原始 Echo 扫描：**2308**；
- 关键帧：**461**，关键帧点数中位数 **135**；
- 回环候选对：**2919**；通过回环几何/ICP 验证的原始匹配：**1713**；最终每源关键帧保留回环边：**150**；
- 姿态图相对 raw 的位姿修正：平移均值 0.0528 m、最大 0.1121 m，航向最大 0.987°。

| 组别 | 指标 | 结果 | 备注 |
|---|---|---:|---|
| A：raw_keyframe | xy RMSE | 6.126 cm | 461 个关键帧 |
| A：raw_keyframe | xy max / end | 10.355 / 7.961 cm | |
| A：raw_keyframe | yaw RMSE / end | 0.308° / 0.467° | |
| B：optimized_keyframe | xy RMSE | **3.383 cm** | 比 raw 降低约 44.8% |
| B：optimized_keyframe | xy max / end | **6.676 / 1.956 cm** | 末端比 raw 降低约 75.4% |
| B：optimized_keyframe | yaw RMSE / end | **0.133° / 0.035°** | |
| B：optimized_keyframe | passed | **true** | 离线筛选条件通过 |

离线真值诊断（只用于验证回环质量）：

| 项目 | xy 中位数 / P90 | yaw 中位数 / P90 |
|---|---:|---:|
| 回环 ICP 测量相对真值 | 3.87 / 7.576 cm | 0.427° / 1.368° |
| 回环 raw 相对位姿相对真值 | 9.059 / 11.606 cm | 0.720° / 0.894° |
| 里程计相邻关键帧边相对真值 | 0.189 / 0.404 cm | 0.0036° / 0.0155° |

观察：
- 回环 ICP 明显降低了回环两端相对平移误差（中位数约 9.06 cm → 3.87 cm），但 ICP 航向误差大于 raw 相对航向（0.427° vs 0.720° 中位数不差，P90 1.368° 明显更差），因此回环航向权重低于里程计航向权重是必要的；
- 在 `underbody_01` 上，回环集中在后段重回区域；姿态图把后段误差拉回，同时前段由较强的相对航向/平移边保持。

## 结论

- 是否采纳：**采纳为离线验证通过的原型，进入下一步在线集成候选；暂不改变在线默认配置。**
- 原因：单个 `underbody_01` 宽域录包上，位置 RMSE、最大误差、末端误差和航向 RMSE/末端误差均下降，且核心算法不依赖 ROS/仿真/真值。
- 对默认配置/安全合同的影响：没有改变任何在线默认开关、安全合同或 250 ms 反馈约束；当前仍是最新 `image` Echo 输入和现有 SVIn2 链路。

## 局限与失败记录

- 只有一条 `underbody_01` 录包，回环主要出现在后段；还没有在 `wide_*`、`svin2_scan_*` 或长跑录包上重复验证；
- 真值只用于离线评分，但参数选择参考了该录包的误差统计，存在过拟合单条路线的风险；
- 回环 ICP 航向 P90 约 1.37°，当前靠低权重压住；后续若需要强航向回环，应加双向匹配/连续帧一致性验证；
- 尚未接入在线 SVIn2/Ceres 因子、`map→odom` 修正或在线建图/规划闭环；
- 只使用 Echo；Omni port/stbd、压力、视觉和 IMU 尚未迁移到同一 contracts/姿态图接口；
- 该脚本是离线 replay/诊断脚本，不是生产定位代码；生产核心在 `src/b0/localization/echo_pose_graph.py`。

## 复现

```bash
# 在 B0 仓库根目录，容器内运行离线 replay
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
- replay 脚本：`experiments/replays/echo_pose_graph_replay.py`
- 单元测试：`tests/b0/test_echo_pose_graph.py`
- 原始录包：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01/raw`（本轮保留）
