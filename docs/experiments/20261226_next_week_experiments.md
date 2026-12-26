# 20261226 下周处理计划：实验分支记录（未纳入正式）

分支：`exp/next-week-limits`（从正式分支 `feat/b0-echo-omniscan3d-sonar` 的 `f3ffefe` 拉出；**不合并、不改正式默认配置**）。
正式分支/默认值保持不变，下午手动验收仍走正式分支。

## 1. 意外发现并修复：到点保持阶段积分饱和导致真值漂走（重要）

在复现移动障碍实验时（`exp_fls_vert_base_01`，FLS 垂直 1°）发现一个独立于障碍的隐患：

- 现象：`goal_arrival_latched 67.4 s` 后进入保持段，SVIn2 位姿一直停在目标附近（结束时状态位姿 `(7.17,-0.07)`），
  但真值从目标 `(7.0,-0.2)` 在 70 s 内漂到 `(3.0,-2.59)`，最后撞上 `storage_crate`（`scene_contact` 失败）。
- 证据：raw 里 `/blurrov2/thruster_manager/input_stamped` 保持段水平力 `Fx` 从 0.25 N 线性涨到 9.9 N
  （`Fy -1.6→-3.2 N`）——位置 PID 积分在“目标附近约 0.1–0.2 m 偏置 + ZUPT 把估计钉住”下持续累积，
  真实运动又不被 SVIn2 感知，于是慢推 → 撞箱。和手动保持是同一类根因。
- 实验修复（`stage3/live_opti_acoustic_survey_reference.py` 的 goal-hold 打补丁分支）：
  进入 `GOAL_HOLD_LOCAL` 后清零 XY 位置积分；误差 ≤0.12 m 时水平力直接 0；>0.12 m 时用与 pilot 同增益
  P/D（Kp=45、Kd=40）限幅 8–35 N 拉回（足以越过 ZUPT 静止门，让 SVIn2 重新跟踪）。
- 验证 `exp_fls_vert_base_02`（同场景，1° FLS）：`completed=True`、`failure=None`、pilot exit 0；
  真值最终 `(7.01,-0.25)` ≈ 目标 `(7,-0.2)`；保持段尾 25% x/y 波动 0.019/0.047 m；无 `run_failed`。
- 建议：这条改动风险低、收益大，待人工确认后可 cherry-pick 回正式分支。

## 2. A* 性能优化（实验模块 `src/b0/navigation/planner3d_fast.py`）

同 API/语义的优化版 A*：padded 平坦占用栅格、预计算邻居偏移与 z 惩罚、整型状态索引、tobytes 查表，
避免 tuple dict / numpy 标量索引开销；另有可选 `heuristic_weight`（默认 1.0 保持最优）。

基准（survey_05 measured volume，容器 cpuset 14-19，单次 plan）：

| 场景 | 原 `Planner3D` | `FastPlanner3D`(w=1.0) | `FastPlanner3D`(w=1.2) | 路径长度 |
|---|---:|---:|---:|---|
| start (0,0,2.1) → goal (7,-0.2,2.1) | 1.50 s | 0.375 s | 0.306 s | 均 11.919 m |
| goal → start（返航） | 4.92 s | 1.25 s | 1.41 s | 均 11.979 m |
| 路径中点动态遮挡（无解） | 1.02 s | 0.22 s | 0.24 s | 均无路径 |

- 3–6× 加速，w=1.0 时路径与基线一致；新增 `tests/b0/test_planner3d_fast.py` 3 项通过
  （连既有 planning 测试共 12 passed）。
- 暂未接线到 runner/默认；后续可在 `--planner-3d` 路径切到 `FastPlanner3D` 并复跑 sonar_70/73/74、roundtrip_65/66。

## 3. FLS 垂直覆盖缝隙实验（临时改 YAML：echo `vertical_fov_deg` 1.0 → 20.0，已还原）

场景：自动巡检 + `--moving-obstacle --moving-crossing=-2.95,-7.5,-3.4,36,44`（与 sonar_66 同穿走廊轨迹，
障碍从 y=-7.5 扫到 -3.4，盒顶深度 2.15 m；机器人经过时深度约 1.9–2.1 m）。

| run | FLS 垂直视场 | slab 最大 mask/confirmed | 路径是否改道 | 真值机器人-障碍最近 XY | 结果 |
|---|---|---:|---|---:|---|
| `exp_fls_vert_base_02` | 1.0°（正式值） | 7 / 6 cells | 否（长 13.3 m 不变） | 0.597 m | completed |
| `exp_fls_vert_wide_01` | 20.0°（临时） | 36 / 36 cells | 否 | 0.439 m | completed |

结论：**只把 FLS 垂直视场改宽并不能触发避让**——live 3D slab/障碍层的输入是 RTAB 光学
`/stage3/map/octomap_full`（纯视觉），并不消费 FLS/声学端点；wide 轮 mask 变大来自光学视角差异。
真正的下一步：把声学/FLS 端点（`/stage3/opti_acoustic/acoustic_map` 或 `/stage3/sonar/points`）
以经过 ROR/SOR/连通域过滤后的形式并入 live dynamic obstacle 层，再配合更宽垂直覆盖（或相机俯仰/多深度扫描）。
YAML 已恢复 1.0°，正式配置未变。

## 4. 绕行段实测规划体覆盖（离线分析，结论：需补观测）

用 `Planner3D` 在 survey_05 体积上把静态路径中点 `(0.93,-3.51)` 附近 0.8 m 设为动态遮挡（模拟 sonar_65/66 绕行需求）：

- `planning_volume_measured.npz`（纯实测）：动态遮挡后 **NO_PATH**（原路径 11.92 m，最优 14 点）；
- `planning_volume.npz`（含 prior fill，free 2310815）：仍 **NO_PATH**；
- `blind_survey_05_fls_free_nr4/planning_volume.npz`：基线即 **NO_PATH**（unknown 更多且 occupied 28081 含噪声）。
- 说明：绕行段缺的是**实测自由体积覆盖**，不能靠滤波/规划器伪造；需要新 survey 路线覆盖绕行带
  （或经过验证的自由空间融合）后再重建 measured volume；在此之前 3D 规划器“停让等待”是认证安全的正确行为。

## 5. 正式分支状态

- 正式分支 `feat/b0-echo-omniscan3d-sonar` 仍停在 `f3ffefe`（走廊掩码修复），本文件与上述代码只在
  `exp/next-week-limits` 分支；`configs/sensors/echo_omniscan3d.yaml` 已还原 1.0°。
- 实验证据目录（未跟踪）：`evidence/phase3/exp_fls_vert_base_01_failed`、`exp_fls_vert_base_02`、`exp_fls_vert_wide_01`。
