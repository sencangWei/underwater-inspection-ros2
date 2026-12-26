# 20261226 自动导航全流程回归 + 点云/占据栅格去噪

状态：completed（自动导航一整轮通过；去噪按开源做法收敛）

## 1. 开源做法调研（去漂浮物/噪点）

检索到的通用/水下点云与占据栅格去噪实践：

- **PCL StatisticalOutlierRemoval (SOR)**：对每个点求 k 近邻平均距离，按 全局均值 ± σ·标准差倍数 剔除离群点；常用 `MeanK=8~50`、`StddevMulThresh=1.0~3.0`。水下声呐类常与 ROR 串联：先 ROR（小半径+高邻居数）去离散噪点，再 SOR 去稀疏漂点。
- **PCL RadiusOutlierRemoval (ROR)**：半径内邻居 < min_neighbors 的点直接删；单独用对“成团的漂浮噪声”无效（CloudCompare 论坛也指出这一点），需要配合统计滤波或连通域/聚类过滤。
- **PDAL `filters.outlier`**：同样提供 `statistical`（mean_k, multiplier）与 `radius`（radius, min_k）两种方法，可作为参数语义对照。
- **RTAB-Map 侧去噪参数**：`Grid/NoiseFilterRadius` + `Grid/NoiseFilterMinNeighbors`（半径搜邻居滤波），`Grid/ClusterRadius` / `Grid/MinClusterSize`（最小簇大小，默认 10），以及 `GridGlobal/OccupancyThr`、`Grid/RayTracing`；OctoMap 本身没有 min-cluster 概念，漂浮团块应在生成 3D 栅格前/显示时按簇过滤。
- 结论：**ROR（局部密度）+ SOR（kNN 均值距离）+ 连通域最小簇过滤** 三段式，对水下噪声（颗粒回声、立体匹配离群、声呐旁瓣/颗粒单点）最稳；本项目核心建图/规划用的数据不改，只在显示发布的派生层做过滤，避免影响已验证的规划体与占位门限。

来源：
- [PCL StatisticalOutlierRemoval 教程](https://pcl.readthedocs.io/projects/tutorials/en/latest/statistical_outlier.html)
- [PCL filters 模块](https://pointclouds.org/documentation/group__filters.html)
- [PDAL filters.outlier](https://pdal.org/en/2.9.3/stages/filters.outlier.html)
- [CloudCompare 论坛：ROR 对簇状离群无效](https://www.cloudcompare.org/forum/viewtopic.php?t=1183)
- [RTAB-Map: What is a cluster (ClusterRadius / MinClusterSize)](https://robotics.stackexchange.com/questions/102811/what-is-a-cluster-in-rtab-map)
- [RTAB-Map issue #1484](https://github.com/introlab/rtabmap/issues/1484)

## 2. 本仓实现（仅显示/派生层）

- `stage3/live_opti_acoustic_cloud.py`
  - 光学点云（RTAB cloud 输入）：ROR（0.25 m 内 ≥3 邻居）→ SOR（k=8, ratio=1.0）→ 连通域过滤（0.25 m 连通，保留 ≥max(30, min(200, 1% 最大簇)) 点）；
  - 声学/全向体素：每体素 ≥3 帧命中 + 6 邻域体素（≥2 帧）支撑 → SOR（k=8, ratio=1.5）→ 连通域过滤（同阈值）。
- `scripts/handoff/live_octomap_view.py`
  - 实时 octomap 叶子：密度 ROR（0.25 m 内 ≥5）→ 连通域（0.16 m 连通，保留 ≥max(40, min(250, 5% 最大连通块))）→ SOR（k=8, ratio=1.2）；
  - 实测规划体（显示用，规划器读原 npz 不变）：ROR（0.15 m 内 ≥2）→ 连通域 ≥50 体素 → SOR（k=8, ratio=1.5）。
- 立方体占据栅格（Marker CUBE_LIST）与点云分属两个 RViz 窗口，半透明立方体（蓝 α=0.22 / 橙 α=0.5）。

离线数据核对（run 02 raw / live_06 raw）：
- octomap（live_06）：5451 叶子 → 密度/连通域后 5427；漂浮噪声团 210、89、15、10、9、1、1 体素全部剔除，主结构 5092 保留；
- octomap（auto_e2e_02）：17361 叶子 → 0.25 m 邻域≥5 后 17258，阈值 212.9，保留 14263（只留大结构簇）；
- 声学云（auto_e2e_02）：连通域 6 个（2234/1093/220/96/15/11）；连通域过滤去除远端 15/11 漂浮小团，保留柱面/面板薄片（220/96）；
- 光学云（auto_e2e_02）：SOR+ROR+连通域后 28411 点，相比原始 RTAB 32420 点去除了 ~12% 稀疏离群/小碎团。

## 3. 自动导航整轮回归（一条龙）

运行：`B0_MANUAL_SECONDS=240 B0_KEEP_RAW=1 B0_ACCEPT_NO_TELEOP=1 bash scripts/handoff/manual-accept.sh B0_live_opti_echo_omniscan3d_auto_e2e_02 232`
- 等 `pilot.jsonl` 出现 `task_started` 后立刻 `touch .local/manual-live/auto`（模拟按 G 切自动巡检；手动→自动交接在 task 后 3.2 s）。

结果（`evidence/phase3/B0_live_opti_echo_omniscan3d_auto_e2e_02`）：
- `summary.json`: `completed=True`, `failure=None`; pilot exit 0；`loss_count=0`、`recovery_count=0`。
- 事件时间（相对 run_started）：`task_started 9.41 s` → `manual_auto_handover 12.61 s` → `goal_arrival_latched 57.19 s` → `task_finished 249.41 s` → `run_finished 254.67 s`。
- Nav2 路径：25 次 `nav_plan_received`（除 1 次回退外均 `depth_profile=true`），x -0.03..7.11，y -0.21..4.71，最大离起点半径 7.11 m（走廊半径 8 m 内），走 +y 绕行（与已验证的 sonar_70/73/74 路线一致）。
- 真值（raw `/bluerov2/odometry`）：最终局部位置 (7.01, -0.23) ≈ 目标 (7.0, -0.2)；最大半径 7.18 m；到点保持段（末 25%）x/y 波动 0.055/0.077 m。
- 全程无 `run_failed` / `clock_watchdog` / `tracking_loss`。

对照与坑：
- 第一次 `auto_e2e_01` 失败：在 ready 后等了 ~25 s（task elapsed ~36 s）才切自动，Nav2 规划选了 -y 侧大绕行（y 到 -4.5），在 (6.55, 4.59) 处半径刚过 8 m 触发 `survey_corridor_exceeded`。**自动交接要像验证跑一样尽早触发**（task 后几秒内），命中 +y 绕行；若用户手动开了一段再按 G，规划器可能根据当时 live grid 选另一侧，需要保证路径仍在 8 m 走廊内（已知行为，不是传感器/去噪问题）。
- 渲染负载：Stonefish 旁观 5 Hz + 两个 RViz 10 FPS 后，900 s 跑满无时钟看门狗。

### 最终代码复跑（e2e_03）

`B0_live_opti_echo_omniscan3d_auto_e2e_03`（domain 232，`B0_MANUAL_SECONDS=240`，KEEP_RAW=1）：
- `summary.json`: `completed=True`, `failure=None`, pilot exit 0；
- 事件：`task_started 11.45 s` → `manual_auto_handover 11.82 s` → `goal_arrival_latched 57.25 s` →
  `task_finished 251.45 s` → `run_finished 256.71 s`；25 次 nav plan，最大半径 7.29 m；
- 真值：最终局部 (7.05, -0.13) ≈ 目标 (7.0, -0.2)；最大半径 7.35 m；保持段 x/y 波动 0.068/0.055 m；
- 最终滤波后的派生点云（raw 复核）：光学云 25569 点（原始 RTAB 29239，34 个连通域）、
  声学云 2983 点（5 个连通域，最小簇 34 点，无 <30 漂浮点）、全向 1499 点；
  octomap 叶子 16600 → 去浮团阈值 203.6 → 保留 13891；无 `run_failed` / `clock_watchdog` / `tracking_loss`。

### 修复：手动开一段再切自动时，规划走宽绕行超出 8 m 走廊

- 根因：pilot 的 `within_corridor` 对半径 8 m 做硬上限，但 Nav2 规划用的 base map 没有把这条走廊当约束；
  切自动时若 live grid 让 -y 侧看起来更便宜，规划器会给出半径 ~8.0 m 的绕行（e2e_01 在 (6.55,4.59) 处
  刚过 8 m 就 `survey_corridor_exceeded`）。
- 修复：`src/b0/adapters/ros2/nav2_replanner_node.py` 新增 `--corridor-radius`，在载入 base map 后把
  距 `stage3_map` 原点（anchor）大于该半径的 free cell 标成 `100`；`combined()`/fallback/`safe_mask`
  都继承该掩码，Nav2 规划器 + 0.55 m clearance 只能把路径留在 ~7.45 m 内。runner 在 `--blind-goal`
  启用时自动传 `--corridor-radius 8.0`（log 里出现 `corridor mask: radius=8.00 m, blocked_cells=...`）。
- 验证 `B0_live_opti_echo_omniscan3d_manual_auto_e2e_04`（domain 232，240 s，KEEP_RAW=1）：
  先手动按前进 2 s（位姿 0.06）→ 松键 12 s 回中锁存到 0.07 → 等 12 s 后才切自动（task+29.39 s，
  模拟操作员手动开一段再按 G）；
  结果 `summary.json` `completed=True`、`failure=None`、pilot exit 0；57 次 nav plan，
  路径最大半径 **7.44 m**（<8），x -0.63..7.41、y -1.05..4.65（+y 绕行）；
  `goal_arrival_latched 108.59 s` → `task_finished 249.52 s` → `run_finished 254.77 s`；
  0 `run_failed` / `tracking_loss` / `clock_watchdog`。

### 修复：到点保持阶段积分饱和导致“估计不动、真值漂走”

- 在移动障碍复现实验（`exp_fls_vert_base_01`，1° FLS）中发现：`goal_arrival_latched` 后 SVIn2 估计一直停在
  目标附近，但真值 70 s 内从 `(7.0,-0.2)` 漂到 `(3.0,-2.59)` 并撞上 `storage_crate`；raw 中保持段水平力
  `Fx` 从 0.25 N 线性涨到 9.9 N —— 位置 PID 积分在“~0.1–0.2 m 位姿偏置 + ZUPT 钉住估计”下持续累积。
- 修复（`stage3/live_opti_acoustic_survey_reference.py` 的 `patch_pilot_feedback` goal-hold 分支）：
  进入 `GOAL_HOLD_LOCAL` 后清零 XY 位置积分；误差 ≤0.12 m 时水平力为 0；>0.12 m 时用 P/D（Kp=45、Kd=40）
  限幅 8–35 N 拉回（足以越过 ZUPT 的 0.03 m/s 静止门，让 SVIn2 重新跟踪）。
- 验证 `exp_fls_vert_base_02`（同移动障碍场景，1° FLS）：`completed=True`、`failure=None`、pilot exit 0；
  真值最终 `(7.01,-0.25)` ≈ 目标 `(7,-0.2)`；保持段尾 25% x/y 波动 0.019/0.047 m；无失败事件。
- 该修复已进入正式分支；A* 性能优化（`planner3d_fast.py`）、FLS 垂直覆盖/绕行覆盖实验保留在
  `exp/next-week-limits` 分支（见 `20261226_next_week_experiments.md`）。

### 修复：声纳点云（Echo/Omniscan）逐帧 map→odom 修正，精度对齐相机

- 根因：云节点把声纳端点累积在 `stage3_odom`（原始 provisional odometry），发布融合云时整团只乘**当前一个**
  `map→odom` 修正；相机点云在 RTAB 优化后的 `stage3_map` 里。机器人静止时两者只差常数（Echo 对真值柱面
  中位 0.067 m），移动/转向后声学点沿旧 odom 轨迹被摊歪（中位恶化到 0.231 m，仅 16% 在 10 cm 内）。
- 修复（`stage3/live_opti_acoustic_cloud.py`）：订阅 `/tf`（live_tf）缓存 `stage3_map→stage3_odom` 历史；
  每个声纳帧在自身时间戳处取对应修正（括号插值，等 TF 最多 1.5 s，早于首帧用首帧、超出末帧用末帧），
  逐帧变换到 `stage3_map` 后再体素化；`acoustic_map`/`omniscan_map`/融合云统一发布为 `stage3_map`，
  不再在发布时对整团做一次刚性平移。统计计数 `fls_map_pose` / `fls_odom_fallback`。
- 用真值柱体验证（同自动巡检路线，raw 复核）：
  | 点云 | 修复前（e2e_03） | 修复后（exp_map_tf_align_02） |
  |---|---|---|
  | Echo 对主柱面径向误差 | 中位 0.231 m，p90 0.312 m，<0.10 m 占 16% | **中位 0.041 m，p90 0.111 m，<0.10 m 占 86%，<0.20 m 100%** |
  | Omniscan 对侧柱面径向误差 | 中位 1.279 m，<0.15 m 占 47% | **中位 0.097 m，<0.15 m 占 66%**（其余点落在海底/其他结构） |
  | 相机对主柱面径向误差 | 中位 0.013 m，<0.10 m 占 92% | 不变（相机点云一直是准的） |
- 结论：相机（双目/RTAB）+ 实测规划体仍是几何真值；修复后 Echo/Omniscan 与真相差 ~4–10 cm，移动场景下
  不再出现 0.2–1.3 m 的突出。Omniscan 侧扫仍是双倾斜 2D 扇面近似，远处/非重叠点不作为精确几何。
- 回归：`tests/stage3/test_live_opti_acoustic_cloud.py` 7 passed；主套件 `tests/stage3 tests/b0`
  结果见下（991 passed，2 既有环境失败）。
