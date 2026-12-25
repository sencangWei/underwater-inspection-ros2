# B0 实时建图结果记录（2026-12-17，原速 1×）

入口：`stage3/run_b0_live_opti_acoustic.py`（Stonefish + SVIn2 + RTAB-Map + native FLS 3D 点云融合）

## 成功轮次对比

| 轮次 | 说明 | completed | 估计器 SHA | 地图更新 | rtabmap.db |
|---|---|---|---:|---:|---:|
| 07 | 原始验收估计器基线 | true | `ef877ba7…` | 73 帧 / 66.4 s ≈ 1.10 Hz | 11,452,416 B |
| 10 | 干净优化估计器 | true | `12c385eb…` | 73 帧 | 11,485,184 B |
| 11 | 优化估计器 + `--octomap-raytracing` | true | `12c385eb…` | 75 帧 | 22,999,040 B |

07/10/11 均：`task_started → task_finished → run_finished`，1 次短暂 tracking_loss 并自动恢复，所有进程退出 0。

## 07/10 数据库与导出（10 轮）
- 数据库：125 个节点，时间 212.13–278.53 s（66.4 s），144 条邻接边 + 2 条其它连接
- 原始录包：688 对双目图、414 帧 FLS、73 条 `/stage3/map/cloud_map`、125 条 `/stage3/map/info` 与 `/stage3/map/octomap_grid`、94 条 `/stage3/opti_acoustic/acoustic_map`、95 条 `/stage3/opti_acoustic/cloud_map`
- 彩色点云导出：`evidence/phase3/B0_live_opti_acoustic_10_export/`，73 个关键帧，轨迹范围约 3.34×1.48×1.42 m、路径 5.88 m；uncut 104,519 点，5 m 65,780 点，4 m 60,278 点，4 m+SOR 53,914 点

## 11 轮：打开 OctoMap free-space ray tracing

参数 `Grid/RayTracing=true`（新增 `--octomap-raytracing` 开关），同一场景/路线原速重跑：

| 栅格统计 | 10 轮（RayTracing=false） | 11 轮（true） |
|---|---:|---:|
| 尺寸 | 134×103 | 149×105 |
| 未知 (-1) | 9857 | 9253 |
| 自由 (0) | 174 | **2917** |
| 占据 (100) | 3771 | 3475 |

自由空间格大幅增加（174→2917），说明射线清空生效；建图/任务流程无异常。

## 待做
- 动态物体清空验证（加入移动障碍后观察旧占据是否被清掉）
- 带真值对照的地图误差评分
- 回环路线 `crate-revisit*` 与 30 分钟长跑
- 正式地图导出（`.bt`/`.ply`）固化

## 12 轮：移动障碍 + 射线清空（动态清除验证）

新增 `--moving-obstacle`：把场景里的动画障碍按动态试验轨迹从 NED (-3.15,-1.28) 移到 (-3.15,0.05)（约 53–90 s），同时保持 `--octomap-raytracing`。原速 1× 完整运行 `completed=true`，所有进程退出 0，`map frames` 与静态轮一致。

- 录包含 `/stage3/evaluation/moving_obstacle` 真值（7244 条 Odometry），障碍确实进场并移动。
- 栅格统计：末图自由 3209、占据 3074、未知 8564；出现"曾占据、后变自由"的格 308 个（静态 11 轮 300 个）。
- 与静态 11 轮对比：只在动态轮出现过的占据格 481 个，其中 83 个后来被清成自由（包围盒约 x 0.36–3.12、y -0.66–4.38 m，位于障碍移动路径附近），说明射线清空可以擦除移动物体留下的占据。两轮轨迹并非逐帧一致，存在 888 个只在静态轮出现的占据格。

## 13 轮：带真值录包的地图精度评分

新增 `--record-truth`（只把 `/bluerov2/odometry` 写进录包供离线评分，不反馈给估计/控制）。原速 1×、射线清空开启，完整运行 `completed=true`。离线评分：

- 关键帧导出 106,264 点；4 m 截断 60,951 点；4 m + SOR 54,502 点；参与配准的双目帧 669 对。
- 对已知静态结构（C2C，单向地图 ROI → 参考表面，非完整场景精度）：
  - `pillar_main`：覆盖 1.00，支撑比例 0.925，中位误差 1.5 cm，P95 0.44 m（4 m+SOR 后 P95 降至 0.27 m）
  - `pillar_side`：覆盖 1.00，支撑比例 0.948，中位误差 3.3 cm，P95 0.16 m（4 m 截断后不在范围内，未计入）
  - `storage_crate`：覆盖 0.99，支撑比例 0.61，中位误差 10.9 cm，P95 0.35 m
- 结论：主柱/侧柱的局部表面几何中位误差在厘米级；箱体与尾部点云误差较大，后续可调匹配/截断参数。

评分文件：`evidence/phase3/B0_live_opti_acoustic_13_score.json`；导出：`evidence/phase3/B0_live_opti_acoustic_13_export/`。

## 14 轮：长路线（两层箱体环绕，约 208 s 任务）原速 1×

命令：`run_b0_live_opti_acoustic.py <out> --domain 232 --box-loop --octomap-raytracing`，优化估计器 + 射线清空，原速 1×。

- `completed=true`，所有进程退出 0；任务窗口 `task_started` 27.73 s → `task_finished` 235.93 s（208.2 s），`run_finished` 241.19 s。
- 任务内 1 次短暂 tracking_loss（约 0.2 s）并恢复。
- RTAB-Map：407 个节点，660 条邻接边 + 2 条其它连接，时间跨度 26.68–240.98 s（214.3 s）；`map frames=328 nonempty=328`（平均约 1.5 Hz）；`rtabmap.db` 62.9 MB。
- 回环：278 次候选被拒（inlier 不足），0 次接受——箱面纹理弱，纯几何/外观回环仍未闭合，和此前已知结论一致。
- 反馈：准入 13,116 次，无异常退出；末图自由格 2745、占据 4485、未知 9528。

## 15 轮：箱面纹理正对照（loop closure 尝试）

新增 `--crate-texture-control`，在 `--box-loop --octomap-raytracing` 路线给箱体加固定纹理后原速 1× 重跑：

- `completed=true`，所有进程退出 0；任务约 208.2 s；1 次短暂 tracking_loss 并恢复；反馈准入 13,166 次。
- RTAB-Map：400 节点；`map frames=329 nonempty=329`；数据库 64.2 MB；Link 统计 `type0=656, type1=20, type2=18`（无纹理 14 轮为 `660/2/0`）。
- 日志中出现了回环候选（前段仍有 inlier 不足拒绝；后段出现通过初步匹配的闭环，但 RTAB-Map 在闭环优化后以 `wrong loop closure` 拒绝，例如 386↔254、387↔245、394↔254 等），最终没有形成可接受的回环校正。
- 结论：纹理正对照让回环候选通过到 RTAB-Map 进一步校验阶段，但在当前 box-loop 路线的弱纹理/重复结构下仍被判为错误闭环；需继续调回环策略或使用更有辨识度的场景正对照。

## 16 轮：调 `RGBD/OptimizeMaxError` 让回环通过（诊断）

15 轮日志给出拒绝原因：回环候选在优化后最大图误差比（max error ratio）为 **3.08–4.99**，超过 RTAB-Map 默认 `RGBD/OptimizeMaxError=3.0`，因此被判为 wrong loop closure。新增 `--loop-optimize-max-error` 诊断开关，设 `6.0` 后重跑同一 `box-loop + 纹理正对照 + 射线清空`（原速 1×）：

- `completed=true`，所有进程退出 0；任务约 208.2 s；无 tracking_loss；反馈准入正常。
- RTAB-Map：397 节点，`map frames=326 nonempty=326`，`rtabmap.db` 68.2 MB；`wrong loop closure` 拒绝 **0 次**；数据库保留非邻接回环连接 `type1=10, type2=6`（如 250↔375、250↔376、250↔391、250↔396、245↔397 等，另有对称条目）。
- 说明：默认 `3.0` 未改；`6.0` 只用于验证回环链路，是否作为正式值需在普通场景（无额外纹理）检查误回环率后再决定。

## 17 轮：无纹理普通场景用 `RGBD/OptimizeMaxError=6.0` 的误回环对照

同一 `--box-loop --octomap-raytracing` 路线，不加 `--crate-texture-control`，只把 `--loop-optimize-max-error` 设 6.0：

- `completed=true`，所有进程退出 0；约 208 s；1 次短暂 tracking_loss 并恢复。
- 411 节点，`map frames=334 nonempty=334`，`rtabmap.db` 59.7 MB。
- 数据库连接 `type0=672, type1=2`，与默认阈值 3.0 的无纹理 14 轮（`type0=660, type1=2`）一致；**没有新增回环连接，也没有 wrong loop closure 接受**；候选仍在 inlier 阶段被拒 327 次。
- 对比结论：当前测试路线中，6.0 只在有纹理正对照的 16 轮放行了真实回环，对普通无纹理场景没有造成误回环；默认值仍保持 3.0，未静默修改。

## 长跑 / 漂移纠正 / 安全防护 / RTAB-Map 卡顿处理（第 18 轮起，2026-12-17）

### 长跑 01（朝内 box-loop，30 min）— 失败
- 仿真约 1073.5 s 触发 `scene_contact: collision_storage_crate`。
- 真值对齐漂移：结束约 xy 1.09 m、z 0.80 m；RTAB-Map 仅 3 对被接受回环（128↔249、852↔971、1200↔1319），回环观测与里程计相对位姿差仅 3–5 cm，`map→odom` 全程只纠正约 1.7 cm。
- 结论：朝内看光滑箱体导致回环太弱，`map→odom` 无法救长时漂移；需要安全防护 + 更可辨识观察方向。

### 长跑 02（朝内 + `--fls-safety`）— 失败
- 新增 FLS 近场安全防护：最近回波 ≤0.46 m 时沿当前艏向后退最多 0.30 m，≥0.60 m 解除。
- 约 761.8 s（任务约 9.3 min）触发 `survey_corridor_exceeded`：位置 z 相对锚点 -0.90 m 到达走廊下限；不是碰撞。
- 期间 1 次 tracking_loss 恢复；FLS 3 次事件但均 `active=false`（最小 0.467 m 未达触发阈值）。
- 建图正常：`map frames=1014 nonempty=1014`，DB 204 MB。

### 长跑 03（朝外 `--long-loop-outward` + `--rtab-pose-feedback` + `--fls-safety`）— 失败
- 新增 `--long-loop-facing out`：绕箱体时相机朝外看有纹理的混凝土结构；新增 RTAB-Map `map→odom` 校正回灌 pilot 位姿。
- 208 s 短跑验证：朝外无反馈最大 xy 漂移约 15 cm / 结束 12 cm、z 11 cm；接反馈后最大约 7.5 cm / 结束 1.8 cm、z 4.2 cm；回环 `type1=172,type2=158`，错误回环 0。
- 长跑约 1202.6 s 触发 `survey_clock_watchdog: clock_stale_or_regressed`，`callback_age=0.507 s`；同刻 RTAB-Map `Maps update=5.69 s, delay=3.67 s`（局部地图 677 节点时地图更新突发卡顿）。FLS 防护 38 次事件，多次 active，无碰撞。
- 结论：回环方向有效，但 RTAB-Map 地图更新突发卡顿拖垮 `/clock` 回调。

### 长跑 04（加 `Rtabmap/MemoryThr=100`、`Rtabmap/TimeThr=150`、`--cpu-isolate`）— 失败
- `MemoryThr` 将 WM 限制到 100 节点（多余节点转长期内存）；`TimeThr=150 ms`；CPU 隔离：pilot/router 0–1、svin2 2–11、stonefish/bag/轻量节点 12–13、rtabmap 14–19。
- 208 s 验证：WM 最大 110（原 677）；`Maps update` 最大 0.48 s（原 2.65 s，长跑中 6.84 s）；`delay` 最大 0.78 s；回环仍正常。
- 长跑约 392 s（6.5 min）触发 `survey_corridor_exceeded`：走廊检查用了地图校正后的位姿；该估计有约 0.6 m 水平误差（真实半径 1.76 m 仍在走廊内，校正后算成 1.23 m < 1.25 m）；RTAB-Map 无卡顿（Maps 最大 0.96 s、delay 0.81 s、WM 110）。
- 结论：地图校正用来改善控制，但走廊安全判断不应直接采用仍有误差的校正位姿。

### 长跑 05（走廊检查改为原始 admitted 位姿）— 失败
- 控制仍用地图校正位姿；走廊安全检查改用原始 admitted 位姿。
- 约 5.3 min 触发 `survey_corridor_exceeded`（原始估计半径 2.158 m，仅超 2.15 m 上限 8 mm）；期间出现 25 次 tracking_loss。
- 原因：朝外观察在某些方向正对缺少纹理的区域，视觉跟踪反复丢失；非地图卡顿/碰撞。FLS 事件 0。

### 208 s 切线视角验证（`--long-loop-facing tan`）
- 相机沿轨道切线方向观察，同时保留箱体/背景纹理；208 s 原速测试：
  - `completed=true`，1 次 tracking_loss；
  - 回环 `type1=146, type2=250`，错误回环 0；
  - 真值对齐漂移：最大 xy≈9.7 cm，结束 xy≈3.7 cm，结束 z≈3.3 cm；
  - `map frames=366/366`，WM 最大 110，`Maps update` 最大 1.21 s，`delay` 最大 0.87 s。

### 长跑 06（切线视角 + 全部修复，30 min）
- 后台启动：`B0_live_opti_long_30min_06`（`--long-loop-facing tan --octomap-raytracing --fls-safety --rtab-pose-feedback --cpu-isolate`；默认 `MemoryThr=100, TimeThr=150`）。
- 结果待记录。

### 长跑 06（切线视角 + 全部修复）— 失败
- 任务约 396.7 s 触发 `scene_contact: collision_storage_crate`；仅 2 次 tracking_loss；回环 `type1=618, type2=1410`，错误回环 0；RTAB 无卡顿（Maps 最大 1.47 s、delay 0.98 s、WM 110）。
- 失败时真实位置距箱心约 0.95 m（已接触），原始估计 1.48 m、地图校正后 1.42 m；切线观察时 FLS 也朝切线方向，箱子在侧面不可见，近场防护与走廊均未触发。
- 结论：切线视角利于回环但使 FLS 对箱体出现侧向盲区；需要让相机/FLS 正对被观测结构。

### 208 s 主柱环绕验证（`--long-loop-pillar`）
- 绕有混凝土纹理的主柱运行，相机与 FLS 正对主柱；208 s 原速测试：
  - `completed=true`，1 次 tracking_loss；
  - 回环 `type1=282, type2=642`，错误回环拒绝 12 次；
  - 真值对齐漂移结束约 xy 10.4 cm、z 0.7 cm；`map frames=379/379`；WM 110，Maps 最大 1.54 s，delay 0.72 s。

### 长跑 07（绕主柱 30 min）— 任务完成，收尾尾巴判失败
- `task_reference_completed=true`，任务从 1341.87 s 到 3143.34 s = **1801.5 s（30.02 分钟）**；6 次 tracking_loss 全部恢复；FLS 防护 26 次记录（无 active 触发）。
- 建图：3433 节点，连接 `type0=6756, type1=5308, type2=13136`，错误回环拒绝 54 次；`map frames=3399 nonempty=3399`；`rtabmap.db` 930 MB；WM 最大 110，`Maps update` 最大 0.98 s，`delay` 最大 0.61 s。
- 任务结束后的 5 秒零推力记录尾巴中，走廊检查发现 z 相对锚点 -0.902 m（下限 -0.9 m），触发 `survey_corridor_exceeded`，pilot 退出码 2，因此被 runner 标成 failed。
- 修正：`task_finished` 之后只记录不判走廊中止；长跑 08 重跑以取得 `completed=true` 干净记录。
- 注意：`MemoryThr=100` 时，RTAB-Map 发布的 `/stage3/map/octomap_grid` 只反映当前工作内存窗口（约最近 100 节点），不是完整 30 分钟累计栅格；完整节点/回环在 `rtabmap.db` 中。若在线规划需要完整地图，应使用数据库导出或放宽 WM/另建全图。

### 长跑 08（绕主柱 + 全部修复，30 min）— 通过
- `completed=true`，所有进程退出 0；`task_reference_completed=true`，任务源时间从 3207.02 s 到 5007.31 s = **1800.29 s（30.005 分钟）**；`run_finished` 正常结束。
- 仅 1 次 tracking_loss 并恢复；FLS 安全防护 43 次记录（均未触发 active）；无碰撞、无走廊中止、无时钟看门狗。
- 建图：3442 节点，连接 `type0=6810, type1=5286, type2=12934`；`wrong loop closure` 拒绝 135 次；inlier 不足拒绝 59 次；`map frames=3408 nonempty=3408`；`rtabmap.db` 约 930 MB；WM 最大 110，`Maps update` 最大 1.18 s，`delay` 最大 0.62 s。
- 最终融合地图已导出到 `evidence/phase3/B0_live_opti_long_30min_08/export/final_fused_map.npz`（声呐 70,795 点 + 光学 1,082 点）。
- 结论：30 分钟原速长跑在最终配置下通过：绕主柱相机/FLS 正对纹理主柱取得回环与近场安全，RTAB 位姿校正反馈控制，FLS 近场防护兜底，WMs/CPU 隔离消除地图更新卡顿，任务尾部不再误触发走廊中止。

### 地图定位精度与 Nav2 静态规划验证（长跑 08 导出）
- 真值对齐（任务前 120 s 刚体对齐，18,019 个采样）：
  - 原始 SVIn2：xy RMSE 12.1 cm / P95 18.8 cm / 最大 20.2 cm / 结束 18.0 cm；z RMSE 7.9 cm / P95 15.6 cm / 结束 17.3 cm；3D RMSE 14.4 cm / 结束 25.0 cm。
  - 地图校正后 pilot 位姿：xy RMSE 11.3 cm / P95 18.4 cm / 最大 31.8 cm / 结束 19.3 cm；z RMSE 5.5 cm / P95 10.9 cm / 结束 11.3 cm；3D RMSE 12.6 cm / 结束 22.4 cm。
- 用 `stage3/run_live_map_nav2_probe.py` 在 `/stage3/rviz/ogm`（拼接 0.06 m 占用栅格）上启动 Nav2 `planner_server` + `SmacPlanner2D`（allow_unknown=false）：
  - 查询 start=(0.81,0.57) → goal=(1.83,-0.09)（`stage3_map` 坐标，robot_radius=0.30 m, inflation_radius=0.55 m）
  - action 状态 4（SUCCEEDED），返回 **22 个路径点、1.434 m**。
  - 结果文件：`evidence/phase3/B0_live_opti_long_30min_08/nav2_probe/result.json`。
- 说明：这是静态地图上的 Nav2 规划接口验证，尚未接入闭环控制/动态重规划；0.55 m 净空在 2D 投影图上无足够安全栅格，本次探针使用 0.30 m 机器人半径/0.55 m 膨胀参数。

### 在线 Nav2 规划循环（2026-12-17）
- 新增 `stage3/live_nav2_replanner.py`：模块内加载基础拼接地图，订阅实时 `/stage3/map/octomap_grid` 叠加新障碍，发布 `/stage3/nav/live_map` 给 Nav2 Costmap；订阅 `/stage3/live_tf` 获取当前位姿；通过 `/compute_path_to_pose` 动作在线请求 Nav2 SmacPlanner2D 路径并发布 `/stage3/nav/plan_path` 给 pilot。
- `run_b0_live_opti_acoustic.py --nav-online` 会自动启动 `nav2_planner`、`nav2_lifecycle_manager` 和 `live_nav2_replanner` 三个在线进程；pilot 通过 `/stage3/nav/plan_path` 接收最新规划路径并闭环跟踪。
- 周期在线重规划验证（`B0_live_opti_nav_online_07`，`--nav-online --nav-online-period 2.0`）：
  - `completed=true`，所有进程退出 0，任务约 30.3 s，1 次 tracking_loss 恢复；
  - Nav2 共收到 23 次 `ComputePathToPose` 请求，23 次 accepted，22 次 `SUCCEEDED` 返回路径；
  - pilot 收到 17 次路径更新并持续跟踪到目标（终点 [1.83, -0.09]）。
- 说明：当前动态移动障碍场景下若实时地图显示路径被堵且没有安全替代路径，Nav2 返回 ABORTED（status 6），replanner 会发布空路径让 pilot 安全保持/停让；要实际绕行需要更大可通行空间或更完整的 3D/自由空间地图。

### 大范围巡检路线与更完整三维地图（2026-12-17）
- 新增 `live_opti_acoustic_wide_survey.py`（`--wide-survey`）：一条覆盖箱体、主柱、侧柱和检测面板方向的大范围多目标巡检路线（约 30 m，10 个航点），深度保持上层 `-0.40 m`，FLS 安全防护 + 位姿校正反馈 + CPU 隔离。
- 同时录制 `/stage3/map/octomap_full`，并关闭工作内存转移（`--rtabmap-memory-thr 0 --rtabmap-time-thr 0`）以保留全图。
- 广域巡检 02（`B0_live_opti_wide_02_failed`，任务约 190.6 s，因后期漂移触发走廊中止，已覆盖绝大部分路线）：
  - 融合地图：**54,026 点**（光学 45,116 + 声呐 8,910），范围 x -0.79～12.77 m、y -4.51～6.74 m、z -6.07～0.10 m；
  - 拼接 2D 栅格：234×204（0.06 m），free **16,674**、occupied 10,273、unknown 20,789（对比长跑 08 free 4,913）；
  - 0.30 m 净空安全格 **2,312**（对比长跑 08 的 242，约 9.5 倍）；0.55 m 净空安全格 222（长跑 08 为 0）；
  - 原生 3D ColorOcTree：933,137 节点，observed free leaves **760,312**、occupied leaves **25,939**，三维范围约 14.0 × 12.1 × 4.5 m；
  - 导出文件：`evidence/phase3/B0_live_opti_wide_02_failed/export/`（`final_fused_map.npz`、`stitched_octomap_grid.npz`），3D 规划体：`evidence/phase3/B0_live_opti_wide_02_native3d/native_map/planning_volume.npz`。
- 说明：广域巡检 03 在约 39 s 因走廊中止（位姿偏离），后续需继续调路线控制/走廊或定位漂移以获得干净的完整广域巡检记录。

### 广域巡检定位漂移修复与干净重跑（wide_04）
- 原因：此前 `--wide-survey` 相机朝行进方向看空旷水域，长时间缺少纹理导致 SVIn2 估计漂移发散（wide_02 后段实际/估计偏差达十余米，地图被拉歪；wide_03 约 39 s 偏离走廊）。
- 修复：广域路线相机/FLS 改为始终朝向有混凝土纹理的结构簇 `(3.85,-1.0)`，保持纹理特征可见再移动；走廊放宽到 2.0 m（物理避障仍由 FLS/障碍净空约束），速度 0.14 m/s。
- 干净重跑 `B0_live_opti_wide_04`：
  - `completed=true`，所有进程退出 0，任务 **217.6 s**（约 3.6 min），1 次 tracking_loss 恢复，无碰撞/走廊中止；
  - 定位漂移（真值对齐）：原始 xy RMSE **7.8 cm**、最大 17.6 cm、结束 17.4 cm；z RMSE 0.7 cm；接地图校正后 xy RMSE 7.3 cm；相比 wide_02 的十余米发散已解决；
  - 融合地图 87,426 点（光学 51,326 + 声呐 36,100），范围 x 0.68–7.76 m、y -1.43–3.81 m、z -6.01–0.28 m；
  - 拼接 2D 栅格 144×108（0.06 m）：free **5,296**、occupied 4,425、unknown 5,831；
  - 原生 3D ColorOcTree：415,196 节点，observed free leaves **344,195**、occupied leaves **12,804**，三维范围约 8.64×6.42×4.80 m；0.55 m 净空下 certified voxels **17,504**（对比 wide_02 3,249）；
  - RTAB-Map：400 节点，`type1=26, type2=180`，错误回环拒绝 36 次；`map frames=377/377`；WM 最大 377，`Maps update` 最大 2.42 s，`delay` 最大 2.92 s。
  - 导出：`evidence/phase3/B0_live_opti_wide_04/export/`、3D 规划体 `evidence/phase3/B0_live_opti_wide_04_native3d/native_map/planning_volume.npz`。

### wide_04 3D 地图规划验证（0.55 m 净空）
- 使用 `B0_live_opti_wide_04_native3d/native_map/planning_volume.npz`（完整 3D ColorOcTree 转 local_ned 体素，144×107×80，0.06 m）：
  - free 344,195、occupied 13,273、UNKNOWN 未知格不可走
  - 0.55 m 整艇净空下 certified voxels：**17,504**；最大连通分量 17,480 格
- 3D 规划：在最大 certified 连通域内选两端点 NED `(1.29,-0.03,2.19)` → `(7.47,-0.27,2.25)`：
  - 结果 **planned**，16 个路径点，长度 **7.788 m**，`all_segments_certified=true`
- 对照：
  - 固定深度切片（z=2.49 m，最大安全层）两端点查询返回 **STOP**（该层自由体素不连通；说明需要允许 3D 深度变化，单定深切片不足以通过）
  - 目标选在 UNKNOWN 体素时返回 **STOP**（未知空间保持不可走）
- 结果文件：`evidence/phase3/B0_live_opti_wide_04_native3d/planning_validation.json`

### wide_04 3D 地图接入在线 Nav2 规划循环
- 新增 `stage3/project_native_volume_to_nav2.py`：将 `planning_volume.npz` 按操作深度切片投影为 Nav2 可用的 2D OccupancyGrid npz（`depth=2.20 m, half_height=0.40 m`，stage3_map 坐标系）。
- wide_04 投影底图：`evidence/phase3/B0_live_opti_wide_04/nav2_base/stitched_octomap_grid.npz`，107×144（0.06 m），free 6,273、occupied 812、unknown 8,323；`nav2_probe_wide3d_b` 静态 Nav2 查询（(1.29,0.03)→(3.75,-1.65)）返回 **42 点、3.156 m**。
- 在线循环：`B0_live_opti_nav_w3d_online_02`（`--nav-online --nav-online-period 2.0 --nav-no-live-overlay --nav-base-map <wide_04 nav2_base>`）：
  - `completed=true`，所有进程退出 0；
  - 30 次 Nav2 `ComputePathToPose` 请求，30 次 accepted，**29 次 SUCCEEDED** 返回路径；
  - pilot 接收 **29 次路径更新**并闭环跟踪到目标 `[3.75,-1.65]`；
  - 说明：在线阶段使用 wide_04 3D 投影底图，关闭实时 2D 栅格叠加（live 2D 栅格是全高度投影，与定深 3D 切片语义不一致，会把其他深度障碍误标到航道）。动态障碍实时叠加需要后续改为投影实时 3D OctoMap 后再叠加。
- `--nav-no-live-overlay` 用于上述 3D 切片底图模式；默认在线模式仍保留实时 2D 栅格叠加。

### 实时 3D 障碍投影接入在线 Nav2
- 新增 `stage3/project_octomap_slab.cpp`（编译到 `.local/stage3-humble/root/opt/ros/humble/bin/project_octomap_slab`）：解码原生 ColorOcTree，只输出与指定 stage3_map Z 深度切片相交的占据叶子；单次解码约 0.04–0.30 s。
- `live_nav2_replanner.py` 新增 `--live-3d-slab`、`--depth 2.20`、`--half-height 0.40`：订阅 `/stage3/map/octomap_full`，按 1 Hz 做深度切片投影并叠加到 wide_04 的 2D Nav2 底图（替代全高度 2D `/stage3/map/octomap_grid` 叠加）。
- 验证 `B0_live_opti_nav_w3d_live3d_01`（wide_04 底图 + 实时 3D slab）：
  - `completed=true`，所有进程退出 0；
  - `octomap_slab_ready` 更新 49 次；Nav2 请求 29 次，**29 次 SUCCEEDED**，pilot 收到 28 次路径更新，闭环完成。
- 动态障碍测试 `B0_live_opti_nav_w3d_live3d_02`（`--moving-obstacle`）：
  - 3D slab 更新 17 次；前面 10 次 Nav2 重规划成功，障碍进入切片后连续 7 次 `ComputePathToPose` 返回 ABORTED（status 6），replanner 发布空路径让 pilot 停让，未发生碰撞；
  - 当前 wide_04 连通安全区仍较窄，障碍堵路后尚无安全绕行分支；随后 pilot 因停让偏移触发走廊中止。

### 更大的连通安全区域：wide_04 认证 3D 安全体投影（safe-union）
- 新增 `stage3/project_native_volume_safe_union.py`：把 `CertifiedSpace(volume, 0.55)` 在深度带 `[1.5, 3.5] m` 内任一层认证安全的三维体素投影到同一 2D 栅格（stage3_map），得到一张**单一连通**的 2D 安全图：
  - 尺寸 107×144（0.06 m），free **1,608** 格，unknown 13,800；
  - 连通分量 **1 个**（1,608 格全部连通），此前 wide_04 固定深度切片在 0.55 m 下只有 2 个分量（852 格）。
- 文件：`evidence/phase3/B0_live_opti_wide_04/nav2_base_safe_union/stitched_octomap_grid.npz`。
- Nav2 静态验证（SmacPlanner2D，起点 (1.29,0.03) → 终点 (7.47,0.27)）：
  - **planned**，104 个路径点，长度 **7.472 m**（此前 fixed-depth 切片无法连接这两个点）。
- 在线闭环验证 `B0_live_opti_nav_safe_union_01`：
  - `completed=true`，所有进程退出 0；
  - Nav2 请求 16 次，**16 次 SUCCEEDED**；pilot 收到 16 次路径更新并到达目标 `[7.47,-0.27]`。
- 说明：safe-union 通过允许路径上的 2D 栅格单元在不同深度选择安全体素来扩大连通区域；实际飞行的定深控制与深度剖面联动仍需后续接入（当前 pilot 保持固定深度）。

### 深度剖面与 3D 路径点送入控制器
- `live_nav2_replanner.py` 新增 `--volume`（wide_04 `planning_volume.npz`）及 `--clearance-3d 0.55`、`--min-depth 1.5`、`--max-depth 3.5`、`--preferred-depth 2.1`、`--max-depth-slope 1.0`：
  - 每条 Nav2 2D 路径在发布前，基于 3D 认证安全体素做动态规划选出一条**光滑深度剖面**（相邻点深度变化受坡度约束、优先 2.1 m 深度）；
  - `/stage3/nav/plan_path` 的 `PoseStamped.pose.position.z` 写入 `stage3_map` 的 `z=-depth_ned`。
- `live_opti_acoustic_nav_route.py` 订阅路径时解析 `pose.position.z`，沿路径插值得到目标深度并返回给 pilot 控制器（不再固定使用 `DOWN_M` 常数）；空路径保持时保留最后深度。
- 验证 `B0_live_opti_nav_depth_01`（wide_04 safe-union 底图 + 3D 路径深度剖面）：
  - `completed=true`，所有进程退出 0；
  - Nav2 请求 17 次，**17 次 SUCCEEDED**，pilot 收到 18 次路径更新；
  - 每条返回路径 `depth_profile=true`，剖面深度范围 **2.13–3.33 m**，终点目标深度 **2.25 m**（不再固定 2.10 m）；
  - 任务正常到达目标 `[7.47, -0.27]`。
- 说明：深度剖面基于 wide_04 3D 认证安全体素生成，route 按路径 z 动态下发目标深度；该验证为 safe-union 连通区域上的 3D 深度执行。

### 深度剖面 + 实时 3D 障碍投影动态闭环尝试
- 运行配置：wide_04 safe-union 底图 + 3D 深度剖面 + `/stage3/map/octomap_full` 实时 3D 深度切片障碍投影 + 移动障碍物；将 FLS 安全阈值按 0.55 m 地图净空校准为触发 0.30 m / 解除 0.42 m（避免在 0.55 m 安全走廊边界误触发后退）；在线 Nav2 costmap 对 safe-union 底图使用 robot_radius 0.05 / inflation 0.10；实时 3D slab 叠加时过滤掉基础 3D 体积中已存在的静态占据叶子（膨胀2格）避免静态结构误挡可变深度安全路径。
- 结果 `B0_live_opti_nav_dynamic_06`（未完成）：
  - 3D slab 更新 14 次；Nav2 在线请求 8 次，**5 次 SUCCEEDED**（返回约 103 点、7.387 m，带深度剖面），**3 次 ABORTED**（障碍进入路径后无安全替代路径）；
  - replanner 发布空路径让 pilot 安全停让，未发生与移动障碍的碰撞；
  - 停让期间触发 `survey_corridor_exceeded` 中止，因此未完成 80 s 任务。
- 结论：动态 3D 障碍可被实时投影并触发 Nav2 重规划/安全停让；当前 safe-union 连通区在障碍堵路后缺少可绕行分支，需要进一步扩大/增密可通行区域后才能真正完成动态绕行闭环。

### 增密/扩展巡检测绘尝试（wide_06 / wide_07）
- 新增 `--wide-dense`（在 wide_04 路线内缩 0.5 m 增加第二条环线）和 `--wide-expand`（外扩更大周界）两个巡检路线变体。
- `wide_06`（双环增密）：运行 363.7 s 后因内环靠近箱体角落净空不足（0.442 m < 0.45 m）触发走廊中止；融合点云 107,120 点、3D free leaves 338,655，但 certified 3D 安全体素 11,757，safe-union 1,507 格（2 个连通分量，最大 1,248），未优于 wide_04。
- `wide_07`（外扩周界）：`completed=true`，257.4 s；
  - 定位漂移（真值对齐）：原始 xy RMSE 28.6 cm，地图校正后 xy RMSE **11.0 cm**，z RMSE 0.9 cm；
  - 融合点云 101,857 点；3D OctoMap 556,867 节点，observed free leaves **463,366**、occupied leaves 15,125，范围约 x -0.12~9.06、y -2.28~5.16；
  - 2D 拼接栅格 157×124：free 7,342（比 wide_04 的 5,296 大）；
  - 但 0.55 m certified 3D 安全体素 16,150（wide_04 17,504），safe-union 1,554 格、最大连通 1,473（wide_04 1,608 单连通），**连通安全区域没有净增加**。
- 结论：外扩路线增加了整体地图范围/自由栅格，但在 0.55 m 净空认证下受观测密度/深度覆盖限制，连通安全区尺寸仍卡在约 1,500–1,600 格；后续需要多深度/多角度覆盖或把多轮地图对齐合并，才能进一步扩大 certified 连通区。

### 多深度 + 多角度巡检（wide_09）
- 新增 `--wide-multidepth`（在 wide_04 外环上让目标深度在约 2.1–2.35 m 间平滑变化）和 `--wide-multiangle`（相机朝向在结构簇方向附近 ±0.15 rad 慢摆），以及 `--wide-speed`；FLS 触发/解除阈值设为 0.30/0.42 m。
- 运行 `B0_live_opti_wide_09`：`completed=true`，253.1 s，1 次 tracking_loss 恢复，无碰撞。
- 结果：
  - 真值对齐漂移：原始/校正后 xy RMSE 17.2/18.7 cm、最大约 38/41 cm；z RMSE 1.2/1.4 cm；
  - 融合点云 105,372 点；3D OctoMap 408,636 节点，free leaves 338,751、occupied leaves 12,472；
  - 2D 拼接栅格 143×106：free 4,649、occupied 4,821、unknown 5,688；
  - 0.55 m certified 体素仅 **6,002**，safe-union 771 格（最大连通 420）——明显差于 wide_04 的 17,504 / 1,608。
- 结论：连续同时摆动深度与相机角度使地图一致性和认证自由空间下降，未能扩大连通安全区域；wide_04 仍是当前最优的连续广域地图。后续若做多视角覆盖，应改为分段静止/慢速小角度停顿采集，避免整段同时变深度+变朝向造成地图退化。

### 分段静止小角度采集（wide_10 / wide_11）
- 新增 `--wide-segmented`（在宽域外环每个中间航点停留 7 s，位置保持静止，相机角度 ±0.25 rad 慢摆）及 `--wide-depth-sweep`（停靠时叠加深度摆动）。
- `wide_10`（静止小角度 + 深度摆动 0.5 m）：`completed=true`，280.6 s；漂移 xy RMSE 8.7 cm（校正后）；融合点云 101,904、free leaves 388,335；但 0.55 m certified 体素 10,945，safe-union 931 格（最大连通 761）——深度+角度同时摆动仍使认证空间下降。
- `wide_11`（静止小角度，深度固定）：`completed=true`；融合点云 104,107、3D free leaves 342,717、occupied 14,342；2D 拼接 free 4,948；0.55 m certified 体素 **16,618**，safe-union **1,496 格（单连通）**。
- 结论：纯静止小角度采集比同时变深度稳定很多，接近 wide_04（17,504 / 1,608），但同一外界路线下仍没有净超过 wide_04；要扩大连通安全区需要改变/增加**空间覆盖位置**，而不是仅在原路线附近静止换角度。

### 改巡检路径扩大空间覆盖：蛇形航带（wide_12~15）
- 新增 `--wide-lanes` 蛇形航带路线（覆盖箱体南侧两条航带 + 西北侧航带及连接段，避免靠近障碍物过近）：最终安全版本 `wide_15` 路线为 (0,0)→(-0.3,-4.7)→(7.8,-4.7)→(7.8,-4.1)→(-0.3,-4.1)→(-0.3,1.5)→(4.0,1.5)。
- 前两次尝试：`wide_12` 因第二航带 y=-1.4 靠近箱体/主柱间隙、跟踪误差触发走廊中止；`wide_14` 因 y=-3.8 仅超箱体净空阈值 2 mm 中止；调整为 y=-4.1 后 `wide_15` 干净完成。
- `wide_15` 结果：
  - `completed=true`，228.6 s，1 次 tracking_loss 恢复，无碰撞；
  - 真值对齐漂移：原始 xy RMSE 26.0 cm，地图校正后 xy RMSE **10.5 cm**，z RMSE 0.9 cm；
  - 融合点云 110,862 点；3D OctoMap 512,242 节点，free leaves **427,858**、occupied leaves 12,246；范围 x -0.48~8.04、y -2.28~5.04；
  - 2D 拼接 free 4,956；
  - 但 0.55 m certified 体素仅 **3,058**，safe-union 768 格（最大连通 428）——远低于 wide_04 的 17,504 / 1,608。
- 结论：增加航带/空间覆盖位置后整体 free leaves/点云变大，但观察多为远距离稀疏视线、自由体素厚度不足，0.55 m 净空认证体积反而变小；目前 **wide_04 仍是认证连通安全区最优的巡检图**。

### FLS 自由空间射线填充（离线融合验证）
- 新增 `stage3/fuse_fls_free_space.py`：
  - 复用 `fls_free.free_ranges` 的保守自由边界（3 束相邻回波一致性、强/弱回波阈值、0.3 m 盲区、0.12 m + `sqrt(3)*0.05` 余量）；
  - 从 raw bag 回放原始时间戳 FLS、`/stage3/provisional/odometry` 和 `/stage3/live_tf`：按 FLS bag 时间取最近的 `stage3_map -> stage3_odom` 校正，将每束自由区间 `[0.3 m, limit)` 按 0.02 m 步长（体素/3）沿射线投影到 `local_ned` 的 `planning_volume.npz` 同分辨率体素；
  - 保守合并规则：只把 `UNKNOWN` 改为 `FREE`，不覆盖 `OCCUPIED`；若射线遇到 RTAB 已占据体素则在该处停止；同一帧内体素去重，再按独立帧投票阈值（`--min-votes`）合并。
- 验证 `wide_04`（base 17,504 certified / 1,608 safe-union 单连通）：
  - FLS 1,363 帧，1,346 帧有 pose，858 帧有自由射线，76,853 条自由射线；
  - votes≥2（默认）：unknown→free 15,364 格；certified **18,183**（+3.9%）；safe-union **1,645** 格（+2.3%，单连通）；
  - votes≥1：18,326 / 1,647；votes≥3：17,963 / 1,629；
  - 输出：`evidence/phase3/B0_live_opti_wide_04_fls_free/`（`planning_volume.npz`、`fls_free_votes.npz`、`summary.json`、`safe_union/stitched_octomap_grid.npz`）。
- 验证 `wide_15`（base 3,058 / 768，5 个分量，最大 428）：
  - votes≥2（默认）：unknown→free 26,627 格；certified **3,778**（+23.5%）；safe-union **817** 格（最大 457）；
  - votes≥1：4,262 / 832（最大 527）；votes≥3：3,470 / 793；
  - 输出：`evidence/phase3/B0_live_opti_wide_15_fls_free/`。
- 回波对齐核查：用同一回放逻辑把 FLS 强回波终点投影到 RTAB occupied 体素（wide_04，81,411 点）：
  - 时间变化 `map -> odom`：57.4% 在 0.06 m 内、70.1% 在 0.12 m 内，中位最近距离 4.7 cm；
  - 固定使用最终 `map -> odom`：49.4% / 66.8%，中位 6.1 cm；
  - 因此采用按观测时间变化的 TF 校正。
- 结论：FLS 自由射线填充可以保守增加未知→自由体素和 0.55 m 认证安全空间；`wide_15` 提升更明显（votes≥2 时 certified +23.5%，votes≥1 时 +39.4%），但绝对覆盖仍是 `wide_04` 最高（18,183 / 1,645）。当前为离线融合；后续在线导航需使用融合后的 `planning_volume.npz` 重新投影 safe-union 并接入。

### FLS 融合地图重新生成 safe-union 并接入在线导航验证
- 使用 `evidence/phase3/B0_live_opti_wide_04_fls_free/planning_volume.npz` 重新运行 `stage3/project_native_volume_safe_union.py`：
  - 0.55 m certified 3D 体素 **18,183**；
  - 深度带 `[1.5, 3.5] m` 的 safe-union 为 **1,645 格、1 个连通分量**（wide_04 原图 1,608 格单连通）；
  - 输出：`evidence/phase3/B0_live_opti_wide_04_fls_free/safe_union/stitched_octomap_grid.npz`。
- 离线 Nav2 探测（SmacPlanner2D，起点 `(1.29, 0.03)` → 终点 `(7.47, 0.27)`，`robot_radius=0.05`、`inflation_radius=0.10`）：
  - `action_status=4`（成功），路径 **104 点、7.472 m**；
  - 输出：`evidence/phase3/B0_live_opti_wide_04_fls_free/nav2_probe_safe_union/result.json`。
- 在线导航仿真验证 `B0_live_opti_nav_flsfree_01`（原速 1×，未调速；`--nav-online --nav-online-period 2.0 --nav-no-live-overlay --nav-replanner-clearance 0.30`；`nav2_replanner` 的 `--base-map` 和 `--volume` 均指向 FLS 融合产物）：
  - `completed=true`，全部进程退出码 0；`tracking_loss` 1 次并恢复；
  - Nav2 在线请求 **17 次，17/17 SUCCEEDED**（status 4），0 次 ABORTED；pilot 收到 18 次路径更新；
  - 每条返回路径 `depth_profile=true`，深度范围 **2.13–3.33 m**，route 按路径深度执行；
  - 任务过程中曾到达目标约 **1.0 cm** 内（约 t=154 s）；任务结束（`task_finished`）时 `target_local≈(7.29, -0.21, 2.19)`，正常完成并安全结束，未发生碰撞或走廊中止。
- 对照 `B0_live_opti_nav_depth_01`（wide_04 原安全图 + 原 `planning_volume.npz`）：同为 17/17 SUCCEEDED、`completed=true`；本次验证说明 FLS 自由空间融合后的地图可直接接入 safe-union、深度剖面和在线 Nav2 闭环流程。

### 动态障碍绕行闭环（FLS 融合地图）
- 运行 `B0_live_opti_nav_dynamic_flsfree_01`（未完成，结果目录为 `_failed`）：
  - 原速 1×；`--octomap-raytracing --moving-obstacle --fls-safety --fls-safety-trigger 0.30 --fls-safety-clear 0.42`；
  - 在线 Nav2：`--nav-online --nav-online-period 2.0 --nav-live-3d-slab --nav-robot-radius 0.05 --nav-inflation-radius 0.10 --nav-replanner-clearance 0.05`；
  - `--nav-base-map`、`--nav-volume`、`--nav-path` 均指向 `B0_live_opti_wide_04_fls_free` 融合产物。
- 结果：
  - 运行约 83 s 后 pilot 以 `survey_corridor_exceeded` 失败（`pilot=2`，其余进程 0），失败位置 local `(2.27, 0.37, 2.54)`；无碰撞、无 `scene_contact`；1 次 tracking_loss 并恢复；
  - 实时 3D OctoMap slab 更新 11 次（最新 1,357 leaves）；
  - Nav2 在线请求 6 次：**5 次 SUCCEEDED，1 次 status 6 ABORTED**（移动障碍进入走廊后无安全替代路径）；replanner 发布空路径，pilot 安全停让；
  - 安全停让后仍发生位置偏移，触发走廊中止。
- 对比 `B0_live_opti_nav_dynamic_06`（原 wide_04 安全图）：5 次 SUCCEEDED / 3 次 status 6，同样在障碍穿越处走廊中止。
- 诊断：
  - FLS 融合 safe-union 仅比原图多 37 格，障碍穿越位置附近仍为单一窄通道，没有可绕行分支；
  - 障碍尺寸 0.5×0.5×0.7 m，叠加 `inflation=0.1 m` 和 `robot_radius=0.05 m` 后占据通道横截面；Nav2 返回 ABORTED 属于几何上无替代路径，而非规划器故障；
  - 当前停让策略（空路径保持当前位置）在障碍持续阻挡时仍会偏移并触发 `survey_corridor_exceeded`。
- 结论：FLS 自由空间融合没有在 wide_04 安全区上产生可见的动态绕行替代分支，动态绕行闭环仍未成功；后续需要把 FLS 融合扩展到具备多分支的更大安全区（或采用更稳健的等待/停让保持策略），才能完成真正的动态绕行。

### 扩大 FLS 融合与第二条可通行分支（多轮融合 + 动态绕行闭环）
- 新增/扩展代码：
  - `stage3/live_opti_acoustic_wide_survey.py`：新增 `--wide-second-branch`（主柱南侧环线）与 `--wide-full-scan`（沿途站点 360° 慢速原地扫描）两种巡检模式，新增对应 `FULL_SCAN_WAYPOINTS`、`SECOND_BRANCH_WAYPOINTS`；
  - `stage3/run_b0_live_opti_acoustic.py`：新增 `--wide-second-branch`、`--wide-full-scan` 参数并向下传递；
  - `stage3/fuse_fls_free_space.py`：新增 `--no-return-range`，对无回波且无强/可疑回波的 FLS 波束，仅在保守短程内（超过即保持 unknown）按自由空间计入；
  - 新增 `stage3/fuse_multi_run_volume.py`：以 `wide_04` 为信任底图，将多轮 FLS 融合体素按占据体素配准平移后融合；只把底图 `UNKNOWN` 用其他轮次观测填充，不覆盖底图 `FREE/OCCUPIED`；可选 1 体素（6 cm）6 邻域自由空间闭运算，仅补单个体素射线间隙且绝不改写 `OCCUPIED`；最终仍按 0.55 m 净空认证。
- 巡检/融合迭代：
  - `B0_live_opti_wide_branch_01_failed`：新南侧路线首版，在返回主柱附近追踪误差使最近距离小于 1.20 m，触发 `survey_corridor_exceeded`；随后把路线在主柱/箱体附近的余量加大；
  - `B0_live_opti_wide_branch_02`（南侧环线单圈）、`branch_03`（分段小角度）、`branch_04`（小角度分段并改看侧柱）陆续提升单轮地图：`branch_04` 原生 certified 4,763，FLS 融合后 5,205，形成南侧单带安全区但尚未接东侧安全区；
  - `B0_live_opti_wide_scan_01/02`：站点 360° 扫描，用于补足南侧-东侧连接桥；`scan_02` 使用 40 s 慢转并在 FLS 融合时启用 `--no-return-range 2.0`（无回波短程自由证据），单独 certified 77 / safe-union 29（仅作补充观测源）。
- 多轮可信融合结果 `B0_live_opti_wide_branch_fused_02`（底图 `wide_04_fls_free` + `branch_04_fls_free` + `scan_02_fls_free_nr20`，`--close-voxels 1`）：
  - 对齐：`branch_04` 相对底图体素平移 `(2,-3,-2)`，`scan_02` 平移 `(-1,-3,-6)`（以占据体素 `<0.08 m` 最近邻数最多、平均距离最小为准）；
  - 闭运算前：certified **25,591**、safe-union **2,618** 格（最大连通 2,599）；闭运算 1 体素补入 28,428 个未知自由体素；
  - 最终：certified **31,008**、safe-union **3,309** 格（最大连通 **3,307**，2 个分量中含 2 格孤立点）；
  - 2D 拓扑验证：在主障碍穿越处人为屏蔽 `x∈[1.6,2.4], y∈[-0.45,1.55]`（含障碍尺寸与膨胀）后，仍存在从 `(1.29,0.03)` 到 `(7.47,0.27)` 的绕行路径（108 格，路径最小 y 约 -2.07），**南侧第二条分支已连通**；
  - 离线 Nav2 探测：`action_status=4`，路径 104 点、**7.323 m**；
  - 文件：`evidence/phase3/B0_live_opti_wide_branch_fused_02/`（`planning_volume.npz`、`summary.json`、`safe_union/stitched_octomap_grid.npz`、`nav2_probe_safe_union/result.json`）。
- 动态障碍绕行闭环验证 `B0_live_opti_nav_dynamic_fused_01`（原速 1×，未调速）：
  - 配置：`--octomap-raytracing --moving-obstacle --fls-safety --fls-safety-trigger 0.30 --fls-safety-clear 0.42`，在线 Nav2 `--nav-online --nav-online-period 2.0 --nav-live-3d-slab --nav-robot-radius 0.05 --nav-inflation-radius 0.10 --nav-replanner-clearance 0.05`，底图/volume/初始路径全部指向 `B0_live_opti_wide_branch_fused_02`；
  - 结果：`completed=true`，全部进程退出码 0，`tracking_loss` 1 次并恢复，无碰撞、无 `survey_corridor_exceeded`；
  - 实时 3D OctoMap slab 更新 **79** 次；Nav2 在线请求 **25 次，25/25 SUCCEEDED**（status 4），0 次 ABORTED；pilot 收到 25 次路径更新，全部 `depth_profile=true`，深度范围 **2.13–3.45 m**；
  - 轨迹显示实际走了南侧绕行分支：规划起点 y 从 `(1.83,-0.03)` 逐步转向 `(3.15,-1.11)`、`(3.39,-1.29)`、`(3.93,-1.29)`、`(5.31,-0.81)`、`(5.97,-0.39)` 后回到目标，最终 `task_finished target_local=[7.47,-0.27,2.13]`，**到达目标**；
  - 对比：此前的 `dynamic_06` 与 `dynamic_flsfree_01` 在障碍处分别有 3 次/1 次 ABORTED，随后停让漂移触发走廊中止；本次多轮融合后完成完整绕行闭环。
- 说明/安全边界：`--no-return-range` 默认 0（关闭）；本次仅用于 `scan_02` 的 2.0 m 短程无回波补充，超过该距离仍为 `unknown`；多轮融合保留底图观测状态，只在 `unknown` 区域填入其他轮次观测；1 体素闭运算仅补 6 cm 级单个体素间隙，`occupied` 始终不被改写；所有认证仍使用 0.55 m 净空。

### 正式地图导出（`.ot` / `.bt` / `.ply`）
- 新增 `tools/export/export_planning_volume_map.py` 与 `stage3/export_octomap_volume.cpp`：将 `B0_live_opti_wide_branch_fused_02/planning_volume.npz` 的保守 `local_ned` 体素转换为 `stage3_map`（Z-up；`map=(north,-east,-depth)`）并导出：
  - `final_fused_map.ot`：6,961,524 B；observed 745,402 leaves（free 720,227 / occupied 25,175），分辨率 0.06 m；范围 x 0.06–10.74、y -5.16–4.20、z -4.50–0.36 m；`.ot` 回读体素计数一致；
  - `final_fused_map.bt`：86,465 B；压缩为 174,132 leaves；回读后按叶节点体积展开的自由/占据体素数与原 745,402 / 25,175 一致；
  - `final_fused_map_occupied.ply`：1,162,196 B；25,175 个占据体素中心（RGB 210/145/70）；
  - `summary.json`：含源文件、分辨率、范围、计数和三个文件的 SHA256。
- 输出目录：`evidence/phase3/B0_live_opti_wide_branch_fused_02/map_export/`。

### 动态障碍绕行闭环重复性测试
- 为检查 `B0_live_opti_nav_dynamic_fused_01` 的重现性，用同一融合地图 `B0_live_opti_wide_branch_fused_02` 和同一参数追加 3 次原速 1× 运行：
  - `B0_live_opti_nav_dynamic_fused_02_failed`（默认 `--static-filter-voxels 2`）：Nav2 15 次成功、4 次 ABORTED（status 6），在南侧分支 `x≈4.4–5.5, y≈-1.2`（stage3_map）出现空路径后停让偏移，最终 `survey_corridor_exceeded`；
  - `B0_live_opti_nav_dynamic_fused_03`（增加 `--static-filter-voxels 5`，将实时 3D slab 中距底图静态占据 5 体素以内的叶子过滤掉）：**`completed=true`**，全部进程 0，tracking_loss 1 次恢复；3D slab 更新 78 次，Nav2 请求 **47/47 SUCCEEDED**，pilot 收到 45 次带深度剖面路径更新（2.13–3.45 m），规划起点 y 最低到 **-1.35**，走南侧分支并到达目标附近 `[7.43,-0.23,2.13]`；
  - `B0_live_opti_nav_dynamic_fused_04_failed`（同样 `--static-filter-voxels 5`）：Nav2 21 次成功、2 次 ABORTED，在 `x≈5.2, y≈-1.05` 空路径后走廊中止。
- 结论：
  - 融合地图的南侧第二条分支和动态绕行闭环**可成功执行**（`fused_01`、`fused_03` 两次成功），但当前在线 3D slab 仍存在偶发的瞬时/离群占据叶子，且南侧桥段较窄，会间歇把 Nav2 的南侧替代路径堵死（`fused_02`、`fused_04` 失败）；
  - 增加静态占据过滤半径能通过一次（`fused_03`），但未消除全部偶发失败；下一步需要给实时 3D slab 增加时间一致性/多帧确认过滤，或继续加宽南侧桥段安全区，才能提高重复成功率；
  - `--nav-static-filter-voxels` 默认 2（保持原行为），仅作为诊断/鲁棒性实验参数。

### 实时 3D slab 时间一致性过滤
- `stage3/live_nav2_replanner.py`：
  - 新增 `--slab-confirm-frames`（默认 2）和 `--slab-window-frames`（默认 4）；
  - 每帧 slab 先按静态占据体素过滤，再投影到 2D base grid 得到 `mask`；维护最近 `window` 帧 mask 队列，只有最近 `window` 帧中至少出现 `confirm` 次的格子才进入 `slab_confirmed` 并叠加到 Nav2 地图；
  - 事件日志 `octomap_slab_ready` 增加 `mask_cells`、`confirmed_cells`、`history`；
  - 单帧离群占据不会立即堵路；持续存在的动态障碍（本场景移动缓慢）经过 2 帧确认后正常阻挡。
- `stage3/run_b0_live_opti_acoustic.py`：
  - 新增 `--nav-slab-confirm-frames`、`--nav-slab-window-frames` 并传给 `live_nav2_replanner`；
  - 保留此前 `--nav-static-filter-voxels`（默认 2）参数。
- 验证：
  - `B0_live_opti_nav_dynamic_temporal_01_failed`（static-filter=2 + temporal confirm2/window4）：slab `mask_cells≈2814`、`confirmed≈2716`，大量静态残余仍进入底图；Nav2 13 成功 / 4 ABORTED，随后走廊中止；
  - `B0_live_opti_nav_dynamic_temporal_02`（static-filter=10 + temporal）：`completed=true`，全部进程 0；78 次 slab 更新，末帧 `mask_cells=1630/confirmed=1641`；Nav2 **39/39 SUCCEEDED**，38 次路径更新，全部深度剖面（2.13–3.45 m），到达目标 `[7.47,-0.27,2.13]`；
  - `B0_live_opti_nav_dynamic_temporal_03_failed`（static-filter=10 + temporal）：Nav2 **16/16 SUCCEEDED**（slab 未再造成 ABORTED），但 pilot 在南侧分支接近主柱处追踪偏移到距离约 1.20 m 边界，触发 `survey_corridor_exceeded`；说明剩余偶发失败主要来自控制走廊对主柱的硬余量与规划路径贴近问题，不是 slab 误挡。
- 说明：时间一致性过滤以约 2 帧（约 2 s）确认延迟换取抗单帧离群；FLS 近场安全保护（0.30/0.42 m）仍独立即时生效。下一步可把 pilot 的硬安全走廊（主柱 1.20 m、侧柱 1.00 m 等）直接投影到在线规划底图，避免规划路径贴着控制拒绝边界。

### 硬安全走廊投影到规划底图与验证
- 新增 `stage3/mask_hard_safety_corridor.py`：把 pilot 的硬安全走廊投影到 2D Nav2 底图：
  - pilot 硬约束（与 `live_opti_acoustic_nav_route.within_corridor` 对齐）：箱体间隙 0.45 m、主柱中心距 1.20 m、侧柱中心距 1.00 m；
  - 额外规划余量默认 `--margin 0.12 m`；违规的自由格写为 `100`（占据，使 Nav2 膨胀层生效），`--blocked-value` 可改为 `-1`；
  - 生成 `hard_corridor_union_m12_occ/stitched_octomap_grid.npz`：自由格 3,309 → **3,238**（移除 71 格：箱体 1、主柱 70、侧柱 0），最大连通 3,236；
  - 离线 Nav2 探测：`action_status=4`，104 点、长度 **7.4723 m**；规划路径到主柱中心最小距离由 1.20 m 提升到 **1.32 m**；
  - 注：余量 0.15/0.20 m 时 Nav2 探测返回 status 6（当前南侧分支太窄，连通性被切断）。
- 在线动态重跑（均原速 1×，使用 `hard_corridor_union_m12_occ` + `fused_02/planning_volume.npz` + temporal slab confirm2/window4 + `--nav-static-filter-voxels 10`）：
  - `B0_live_opti_nav_dynamic_corridor_01_failed`：Nav2 14/14 成功，但在约 14.5 s 发生 `scene_contact: collision_pillar_main`；该轮估计器相对真值 xy RMSE 约 26 cm、最大约 48 cm，反馈估计路径距主柱 1.32 m 而真值位置距主柱仅约 1.06 m，撞上主柱；说明仅靠名义硬走廊投影无法抵消较大 VIO 漂移；
  - `B0_live_opti_nav_dynamic_corridor_02_failed`：Nav2 34 次成功 / 8 次 ABORTED，接近目标处出现空路径后走廊中止；仍存在间歇性 slab/障碍误挡。
- 结论：硬安全走廊投影离线有效（路径明显离开主柱边界），但闭环验证仍未稳定通过；需要同时加宽南侧分支安全区（使更大余量可用）、改善/反馈定位漂移，并继续完善实时 3D slab 过滤，才能把动态绕行成功率提高。

### 仿真 IMU 澄清与工业级 IMU 替换
- 澄清当前仿真 IMU：不是相机 IMU，也不是 D455/BMX055 等器件；是 Stonefish 独立的 `<sensor name="imu" type="imu">`，挂在 `base_link`（xyz=0, rpy=0），旧配置为 50 Hz 通用白噪声：
  - `angle=0.002 rad`、`angular_velocity=0.001 rad/s`、`linear_acceleration=0.005 m/s²`；
  - SVIn2 旧参数：`sigma_g_c=1.414e-4 rad/s/√Hz`（约 0.0081°/s/√Hz）、`sigma_a_c=7.071e-4 m/s²/√Hz`（约 72 µg/√Hz）、偏置先验 `sigma_bg=0.03`、`sigma_ba=0.1`。
- 新增 `stage3/industrial_imu.py`，`run_b0_live_opti_acoustic.py` 默认 `--imu-profile industrial`（可选 `legacy`）：
  - ADIS16495 级工业 IMU 仿真配置（非硬件标定）：100 Hz（与 100 Hz 物理步长一致）；
  - 陀螺噪声密度 `0.0022°/s/√Hz`（`3.84e-5 rad/s/√Hz`），加速度计 `4e-5 m/s²/√Hz`；
  - 偏置先验收紧：`sigma_bg=2e-4`、`sigma_ba=2e-3`、`sigma_gw_c=4e-7`、`sigma_aw_c=4e-6`、`tau=3600`；
  - 自动写入每次运行 `config_snapshot/robot.scn` 和 `svin2-application.yaml`，并在 `sensor-profile.json` 记录 `imu_profile/imu_hz/imu_noise/imu_params`。
- 验证：
  - `B0_live_opti_nav_imu_industrial_01`（工业 IMU，fused_03/hard_corridor_m40 底图，静态在线导航，无移动障碍）：**`completed=true`**，全部进程 0，Nav2 **38/38 SUCCEEDED**，任务 79.75 s；真值对齐漂移：xy RMSE **4.8 cm**、最大 11.8 cm、结束 6.3 cm，z RMSE 1.0 cm；
  - 对照 `B0_live_opti_nav_imu_legacy_01_failed`（同路线 legacy IMU）：50.4 s 后接近目标时走廊中止；该短窗口内 xy RMSE 2.3 cm、最大 5.5 cm；
  - 说明：单次对比还不足以严格分离 IMU 与路线/控制随机性（窗口长度与是否完成不同）；但工业 IMU 配置已成功加载并完成完整静态在线导航，漂移保持厘米级。
- 另：多轮融合扩展 `B0_live_opti_wide_branch_fused_03`（纳入 branch_02/03 与 scan_01）得到 certified **38,275**、safe-union **3,902** 格（单连通）；硬走廊余量 0.40 m 下离线 Nav2 探测仍成功（104 点、7.77 m）。

### 工业 IMU vs legacy IMU 严格 A/B 对比
- 对比条件完全相同（除 `--imu-profile`）：原速 1×；同一 `fused_03` 硬走廊（余量 0.40 m）底图与 3D volume、同一初始路径、静态在线 Nav2（无移动障碍、无实时 3D slab 叠加）、`--nav-online-period 2.0 --nav-no-live-overlay`、固定 `--nav-seconds 45`。
- 结果：
  - `B0_live_opti_nav_imu_ab_industrial_45`：`completed=true`，Nav2 32/32 SUCCEEDED，任务 45.22 s，tracking_loss 1 次恢复；真值对齐漂移 raw xy RMSE **1.7 cm**、最大 **3.1 cm**、结束 1.9 cm，z RMSE **0.8 cm**、结束 0.4 cm；地图校正后 xy RMSE 1.7 cm、最大 2.8 cm，z RMSE 0.8 cm；
  - `B0_live_opti_nav_imu_ab_legacy_45`：`completed=true`，Nav2 30/30 SUCCEEDED，任务 45.23 s，tracking_loss 1 次恢复；raw xy RMSE **2.4 cm**、最大 **6.3 cm**、结束 1.9 cm，z RMSE **2.2 cm**、结束 3.6 cm；地图校正后 xy RMSE 1.7 cm、最大 4.2 cm，z RMSE 2.1 cm。
- 对比结论：在相同路线/时长/底图下，工业 IMU 的原始估计 xy RMSE 降低约 29%（2.4→1.7 cm），最大误差降低约 51%（6.3→3.1 cm），z RMSE 降低约 64%（2.2→0.8 cm）；地图校正后 xy RMSE 持平（均 1.7 cm），但最大 xy 误差更低（4.2→2.8 cm）、z 误差更低。**工业 IMU 方向正确、没有变坏，静态导航精度有可见改善。**

### Echo + Omniscan 3D 双声纳仿真配置（新分支）
- 分支：`feat/b0-echo-omniscan3d-sonar`；所有修改前文件备份在 `.local/backups/b0-echo-omniscan3d-20261218/`。
- 新增 `stage3/sonar_hardware.py`，集中定义两套声纳布局，`run_b0_live_opti_acoustic.py` 新增 `--sonar-profile {echo_omniscan3d,legacy}`，**默认 `echo_omniscan3d`**：
  - `optical_acoustic_fls`（前向 Echo）：256 束 / 水平 120° / 量程 0.2–30 m，水平扇面挂载在 `xyz=(0.24, 0, 0.04)`、`rpy=(90°, 0, 90°)`，频段与硬件 Echo 700 kHz 模式对齐；硬件 25 Hz、垂直扇面 20°，仿真为保持 1× 实时使用 256 个距离 bin、高程扇面厚度 1°、更新率 10 Hz，硬件值分别记录在 `sensor-profile.json` 的 `hardware_vertical_fov_deg` / `hardware_rate_hz` 中。
  - `omniscan3d_port` / `omniscan3d_stbd`（Omniscan 3D 450 SS 双舷侧扫近似）：每个 128 束 / 90° 垂直扇面 / 0.8° 沿航迹厚度 / 0.5–30 m；硬件 20 Hz，仿真更新率 10 Hz 并记录 `hardware_rate_hz`；两个扇面共用一个机体下面中心安装点 `xyz=(0, 0, 0.22)`（base FRD，0.22 m 向下；位于艇体下方中部），分别向斜前方左右舷侧扫（航向偏角 45°，即 port 前左、stbd 前右），并向下倾斜 12°（`rpy=(0, 78°, ∓45°)`）。
  - 录制话题新增 `/bluerov2/omniscan3d/port/image`、`/bluerov2/omniscan3d/stbd/image`，与 `/bluerov2/optical_acoustic_fls/image` 一起记录。
- 配套修改：
  - `live_opti_acoustic_cloud.py`：按场景布局解析 FLS 参数；Echo 作为主声纳生成 acoustic map；两个 Omniscan 3D 侧扫扇面也投影成 3D 端点，发布 `/stage3/omniscan3d/cloud_map` 并并入 fused cloud（source=3）；
  - `fls_free.py` / `fuse_fls_free_space.py`：自由空间计算支持任意 bins/beams/range/neighbor_bins，保持 legacy 默认行为不变；
  - `fls_profile.py`：验证/录制/快照 manifest 按布局区分，`sensor-profile.json` 记录 `sonar_profile` 与完整 `sonar_layout`；
  - `live_opti_acoustic_safety.py`：FLS 近场保护从 pilot 环境读取新几何参数。
- 验证：
  - 相关单测 61 项全部通过（含新增 `test_sonar_hardware.py`）；
  - 原速 1× 完整 `--box-loop --octomap-raytracing` 仿真：`B0_live_opti_echo_omniscan3d_01`，**`completed=true`**，所有进程正常退出；
    - Echo：`fls_received=2265`、`fls_integrated=2156`、`fls_endpoints=271,992`、`fls_no_return=88`；
    - Omniscan 3D port：`received=2273`、`integrated=533`、`endpoints=17,779`；stbd：`received=2363`、`integrated=803`、`endpoints=34,729`；
    - fused cloud 发布 313 次；RTAB-Map 地图帧 308 帧非空；双目 1985/1985 提交完成；tracking_loss 16 次均恢复；任务完成。
  - 失败路径保留记录：首次 3D 配置使用 1024 bins / 20° 扇面时 Stonefish FLS 计算着色器过重导致首帧相机超时，改为 256 bins / 2° 高程扇面后可实时运行；之后修复 Omniscan 图像 `frame_id`（Stonefish 使用 `bluerov2/<sensor_name>` 而非话题路径）后处理成功。
- 结论：双声纳配置已写入仿真并可完整跑通，Echo 前向宽扇面和 Omniscan 3D 侧扫 3D 端点都已进入在线点云。当前 Omniscan 3D 是“两个侧扫扇面 + 运动累积”的近似，不是官方 16 通道干涉成像；其 3D 前端几何/高程精度与真实 Sonoptix/Cerulean API 仍需实机/离线数据校验。仿真为了保持 1× 实时，对 Echo 高程扇面厚度和距离 bin 数做了近似，指标对比时需注意这一点。


### Echo + Omniscan 3D 三步接入与 A/B（宽域巡检）
- 目标：① Echo 自由空间重新生成 3D planning volume 与 2D safe-union；② Omniscan 3D 接入 planning volume 占据层；③ 同路线/同时长比较 legacy 与新配置的定位漂移、地图覆盖。
- 新增/修改：
  - `stage3/fuse_omniscan3d_volume.py`：回放 raw bag 中 `omniscan3d/port|stbd` 图像、`/stage3/provisional/odometry`、`/stage3/live_tf`，将强回波端点投影到 `local_ned`，累计独立帧票数；只有票数 ≥ `--min-votes`（默认 2）的体素写入 planning volume 的 `OCCUPIED` 层，不扩展 free/unknown；输出 `planning_volume.npz`、`omniscan3d_votes.npz`、`summary.json`。
  - `run_b0_live_opti_acoustic.py`：非 raw 运行始终录制 `/stage3/map/octomap_full`，便于离线解出 native 3D planning volume。
  - 仿真声纳参数：Echo/Omniscan 更新率均降到 10 Hz（硬件参数分别保留 25/20 Hz 于 `sensor-profile.json`），Echo 高程厚度 2°→1°，以减少 Stonefish FLS 渲染对双目采集的干扰。
- 宽域 A/B 结果（同 `--wide-survey --octomap-raytracing --record-truth`，原速 1×）：
  - `B0_live_opti_echo_omniscan3d_wide_03`（新配置）：`completed=true`，tracking_loss **32** 次（全部恢复），双目 2236/2236 完成、not_ready 364，Echo 2334 帧 / 267,359 endpoints，Omni port 925 帧 / 17,692 endpoints、stbd 734 帧 / 17,985 endpoints；真值对齐原始 xy RMSE **9.9 cm**、最大 23.9 cm、结束 23.9 cm，z RMSE 1.8 cm；地图校正后 xy RMSE **7.2 cm**、最大 28.3 cm、z 1.9 cm；native 3D 地图 free 161,450 / occupied 9,316 / unknown 495,438。
  - `B0_live_opti_legacy_ab_wide_01`（legacy 对照）：`completed=true`，tracking_loss **1** 次，双目 2260/2260 完成、not_ready 2，Echo 1357 帧 / 78,175 endpoints；真值对齐原始 xy RMSE **5.8 cm**、最大 11.4 cm、结束 10.7 cm，z RMSE 0.9 cm；地图校正后 xy RMSE **5.8 cm**、最大 22.8 cm、z 1.5 cm；native 3D 地图 free 158,574 / occupied 10,007 / unknown 426,013。
- Echo 自由空间融合与纯 FLS（`fuse_fls_free_space.py`）：
  - 新配置：`fls_frames=2334`、`fls_with_free=2305`、`free_rays=253,575`、`free_voxels_visited=1,187,573`；certified 3,039→**3,199**，free 161,450→**170,113**，safe-union **299** 格（原 281，单连通）。
  - legacy：`fls_frames=1357`、`fls_with_free=813`、`free_rays=73,816`、`free_voxels_visited=636,546`；certified 1,831→**1,873**，free 158,574→**193,722**，safe-union 356 格（不变，单连通）。
- Omniscan 3D 占据层融合（`fuse_omniscan3d_volume.py`，min_votes=2，max_range=12 m）：
  - `images=4676`、`with_pose=4616`、`with_return=1659`、`endpoints=35,677`、`inside_volume=12,778`、`voxels_with_vote=1010`、confirmed **857**；
  - occupied 新增：unknown→occupied **398**、free→occupied **387**、already occupied 72；总 occupied 9,316→**10,101**；certified 保持 3,199，safe-union 保持 299；
  - 结果目录：`evidence/phase3/B0_live_opti_echo_omniscan3d_wide_03_fused/`，safe-union 在 `..._safe_union/`，硬走廊 m12 在 `..._hard_corridor_m12/`（299 格，移除 0，单连通）。
- 结论（诚实评估）：
  - 三步链路已接通：Echo 自由空间生成新 planning volume / safe-union，Omniscan 3D 端点写入同一 planning volume 的占据层，且宽域 A/B 完成；
  - 定位（SVIn2/OKVIS）仍未改，也不使用声纳；新配置的声学端点明显更多（Echo 267k vs 78k；Omni 35.7k inside volume），但**当前仿真里新声纳渲染负载导致双目 not_ready 和 tracking_loss 显著增加（364/32 vs 2/1），宽域漂移反而变差（raw 9.9 cm vs 5.8 cm；mapcorr 7.2 cm vs 5.8 cm）**，safe-union 299 格也少于 legacy 356 格；
  - 因此目前不能宣称“新双声纳让定位建图更好”；增益在声学数据量与 3D 端点，代价是仿真渲染/定位稳定性。下一步应优先降低仿真 FLS 渲染对双目/时钟的影响（进一步简化 FLS 仿真或分离渲染线程/GPU），再重跑同路线 A/B；动态避障闭环尚未用新底图验证（新 safe-union 仅 299 格，覆盖不足以替代 fused_03 的南侧分支）。
  - 补充小范围 box-loop A/B：新 `B0_live_opti_echo_omniscan3d_02`（tracking_loss 7、raw xy RMSE 6.2 cm、z 1.8 cm）对 legacy `B0_live_opti_legacy_ab_01`（tracking_loss 1、raw xy RMSE 7.7 cm、z 6.6 cm），小窗口下新配置 xy/z 漂移更好，但原生地图 certified/safe-union 很小（137→135 / 41→40），仅作补充。

### SVIn2 × Echo/Omniscan 3D 声纳定位因子（进行中）
- 现状澄清：当前 stage3 实时建图入口默认关闭 SVIn2 声纳因子（`isSonarUsed: false`，`native_sonar_factors: false`）；实际定位为双目 + 工业 IMU + 压力。
- 新增 `stage3/native_sonar/`：基于本地 SVIn2/OKVIS 源码和优化构建产物，生成带声纳因子的 `okvis_node`：
  - `Subscriber.cpp` 订阅 Echo、Omniscan port/stbd 图像；
  - `Estimator.cpp` 在 Ceres 因子图中加入基于滑动时间窗声纳地图的平面残差；
  - Echo 使用 2D 水平扇面线拟合，Omniscan 使用 3D 平面拟合（降低权重、限制平面质量）；
  - 支持环境变量 `B0_NATIVE_SONAR`、`B0_NATIVE_SONAR_MASK`、`B0_NATIVE_SONAR_SIGMA`、`B0_NATIVE_SONAR_OMNI_SIGMA`、`B0_NATIVE_SONAR_MAX_AGE` 等调试开关。
- 当前稳定性结果（宽域巡检，原速 1×，弱权重 Echo σ=5.0 m / Omniscan σ=10.0 m）：
  - `B0_live_opti_sonar_all_wide_12`：completed=true，tracking_loss 35 次均恢复；raw xy RMSE 6.7 cm，mapcorr xy RMSE 5.5 cm；
  - `B0_live_opti_sonar_all_wide_13`：completed=true，tracking_loss 39 次均恢复；raw xy RMSE 12.5 cm，mapcorr xy RMSE 10.5 cm；
  - 对照 `B0_live_opti_sonar_off_wide_02`（关闭声纳因子）：completed=true，tracking_loss 54 次均恢复；raw xy RMSE 8.3 cm，mapcorr xy RMSE 16.6 cm。
- 结论：弱权重下 Echo+Omniscan 可稳定完成整轮，精度与关闭因子的对照处于同一水平/部分指标持平或略好，但尚未显著超过纯 VIO 基线；后续继续优化关联筛选、权重和动态场景下的稳定性。
- SVIn2 声纳因子权重调参结果（宽域巡检，Echo + Omniscan 组合）：
  - Echo σ=5.0 m / Omni σ=10.0 m：`all_wide_12` raw xy RMSE 6.7 cm、mapcorr 5.5 cm；`all_wide_13` raw 12.5 cm、mapcorr 10.5 cm；
  - Echo σ=2.0 m / Omni σ=5.0 m：`all_wide_14` completed=true、tracking_loss 50 次均恢复，raw xy RMSE 7.2 cm、mapcorr 5.4 cm，z RMSE 2.7/2.2 cm；
  - Echo σ=1.0 m / Omni σ=2.0 m：`all_wide_15` completed=true、tracking_loss 41 次均恢复，raw xy RMSE 7.8 cm、mapcorr 5.9 cm，z RMSE 1.6/1.2 cm；
  - 对照 `off_wide_02`（关闭声纳因子）：raw xy RMSE 8.3 cm、mapcorr 16.6 cm；
  - 当前默认改为 Echo σ=2.0 m / Omniscan σ=5.0 m；组合声纳因子可稳定完成整轮并接近纯 VIO 基线，但尚未明显超越。

### 恢复原有 SVIn2 声纳测距因子（SonarError）并 A/B
- 恢复旧 `SonarError` 测量因子路径，不再只用弱权重地图平面因子：
  - `stage3/native_sonar/build.py` 的 Subscriber 补丁新增 `B0_SVIN2_ECHO_SONAR=1` 分支，订阅 Echo 图像，将波束峰值解码为 `(range, heading)` 并调用 `vioInterface_->addSonarMeasurement`；
  - `Estimator.cpp` 原有 `SonarError` 路径把测量与已初始化视觉地标在距离/方位角/俯仰角门限内唯一关联，作为一元距离因子加入 Ceres；
  - 声纳几何改为与 `stage3/sonar_hardware.py` / `sonar_mount()` 一致的 FRD 坐标（`FLIP` 变换，Echo 杆臂 `T_SSo=[0.24,0,-0.04]`），修正原来方位角左右镜像、杆臂竖直符号不一致的问题；
  - 关联门限沿用旧 stage2 验收值：方位角 1°、俯仰角约 2.86°、距离 0.116 m（对应 Echo 约 1 个距离 bin）。
- 运行入口：`--sonar-profile echo_omniscan3d` 默认 `--sonar-factors on` 即恢复的 Echo SonarError 因子；`--sonar-factors map` 保留原 Echo+Omniscan 地图平面因子；`--sonar-factors off` 关闭；`--native-echo-sonar` 为显式别名。
- 同一宽域巡检、原速 1×、工业 IMU、同一 native 二进制的 A/B（`wide_drift_clean.py`）：
  - `B0_live_opti_echo_sonar_ab_on_04`（SonarError 开）：completed=true，tracking_loss 28 次均恢复；声纳因子约 600 条；raw xy RMSE 3.9 cm、xy_max 9.2 cm、z RMSE 4.5 cm；mapcorr xy RMSE 4.6 cm、xy_max 22.4 cm、z RMSE 3.1 cm；
  - `B0_live_opti_echo_sonar_ab_off_01`（声纳因子关）：completed=true，tracking_loss 61 次均恢复；raw xy RMSE 5.4 cm、xy_max 10.1 cm、z RMSE 1.5 cm；mapcorr xy RMSE 7.2 cm、xy_max 28.6 cm、z RMSE 2.0 cm；
  - 对照：xy 原始漂移下降约 28%，地图校正后 xy 漂移下降约 36%，tracking_loss 明显减少；z 方向本次略高于关闭组，需更多重复试验确认。
- 说明：`--native-fls-orbit` 旧竖扇自适应圆柱因子仍保留在 runner 中，但当前 `--long-loop --long-loop-pillar` 过渡段会在约 32 秒触发 `survey_corridor_exceeded`（过渡路径在箱体环与主柱环之间切入箱体环内半径），本次 A/B 使用的是同一原 `SonarError` 测距因子经 Echo 波束恢复后的路径。

### 3D 侧扫改到机体下面中心后的验证与精度排查（2026-12-21）
- 新布局验证：`B0_live_opti_echo_omniscan3d_underbody_01`（宽域巡检、原速 1×、`echo_omniscan3d`、`--sonar-factors on`、工业 IMU、默认 calibrated 协方差）：
  - `completed=true`，任务窗口约 231.0 s，`tracking_loss=48` 次全部恢复；`capture_complete=true`；除 `svin2` 在正常关闭时为 -6 外其余进程退出 0；configured 事件确认 `covariance_calibrated=true`。
  - `sensor_profile` 确认新布局：Omni port/stbd 共用 `xyz=[0,0,0.22]`、`rpy=[0,78,-45]/[0,78,45]`；Echo 仍为 `[0.24,0,0.04]`、`rpy=[90,0,90]`。
  - Omni 端点数量显著增加：port **87,698**、stbd **78,902** endpoints（对照 `on_04` 为 19,009 / 19,664，约 4.6x / 4.0x）；Echo **278,661** endpoints（对照 268,605，基本不变）；Echo 因子约 600 条。
  - `wide_drift_clean.py`：window 231.0 s，n=2176；raw xy RMSE **6.1 cm**、xy_max 10.4 cm、xy_end 8.2 cm，z RMSE 2.6 cm、z_end 6.4 cm；mapcorr xy RMSE **5.7 cm**、xy_max 21.0 cm、xy_end 4.2 cm，z RMSE 2.0 cm、z_end 1.1 cm。
- 精度未到 1 cm 的原因核查（与历史记录对照）：
  - 历史 <1 cm 来自局部小步/近静止路线，不是宽域长路线：`b0-local-detour-181-183-20261216` 的 183 轮水平 RMSE **0.62 cm**、P95 1.34 cm，但任务 96.6 s、真值净位移仅约 1.88 m，且评分 `acoustic_factors=0`（声呐因子并未实际加入），配置为 200 Hz 物理/IMU；178 轮为 0.95 cm。
  - 竖扇绕柱 152 轮复验 `orbit.json`：在线捕获 xy RMSE 0.97 cm；离线 off/on 全程水平 RMSE 均为 **0.90 cm**（声呐因子开关差异很小）；说明旧 1 cm 主要是短时/低速 VIO+IMU 精度，不是靠强声呐因子。
  - 230 s 宽域巡检历史 raw xy RMSE 本身就在 **3.9–12.5 cm** 范围：`on_04` 3.9 cm、`off_01` 5.4 cm、`wide_03` 9.9 cm、`all_wide_13` 12.5 cm；mapcorr 4.6–10.5 cm。本轮 6.1 / 5.7 cm 处于同一波动范围，新布局把 Omni 端点提高了约 4 倍，且 Echo 几何未变，不能把 6 cm 归因于“竖直扇变水平扇+多侧扫”。
  - 误差增长与长时间运动/跟踪丢失相关：宽域中间段累积漂移到 10–20 cm 量级，后段靠地图/回环校正拉回；1 cm 级局部精度主要出现在起步/近静止阶段。
- 尝试压精度（权重实验，已否决并回滚）：
  - 在 Echo SonarError 上把权重从 σ=1.0 m 提高到 σ=0.05 m 并加 Huber 1.5，跑同一宽域路线 `B0_live_opti_echo_omniscan3d_underbody_sigma005_01`：`completed=true`，但 raw xy RMSE **23.0 cm**、max 37.0 cm、end 36.8 cm，mapcorr **18.9 cm**、tracking_loss 87；明显恶化。
  - 判断：直接加重会放大错误地标关联（当前关联门限下仍有错误关联），不能作为当前方案的调参方向；该实验的 `build.py` 修改已撤销并重建原二进制，源码树保持干净，未提交。
  - 后续要压宽域长路线精度，应优先做：① 更稳健的声纳-视觉几何关联/外点剔除（或圆柱/平面几何因子，而不是单纯加权）；② 在仿真上把物理/IMU 提到 200 Hz 与旧 183 轮条件对照；③ 改善回环/地图校正反馈和长时间跟踪连续性。

### 宽域长路线精度继续排查（2026-12-21，实验记录）
- 说明：本轮多次长跑中 Stonefish 出现间歇性 `SIGSEGV (-11)`/时钟冻结，若干失败轮是仿真进程异常而非算法本身；以下结果按实际运行记录保留，不能把失败轮直接当作配置优劣结论。
- 已尝试的配置（均在 `echo_omniscan3d` 新布局、原速 1× 下，源码改动已全部回滚）：
  - **720p + CLAHE**（`underbody_720pclahe_01_failed`）：约 93.6 s 后跟踪丢失退化失败；日志出现 `VIO camera input loss ... camera=1`，SVIn2 处理 1280×720 帧速度不足、相机队列丢帧；当前机器（i5-13500HX / WSL2）不适合 720p + 4 路 FLS 实时跑。
  - **480p + CLAHE**（`underbody_clahe_01_failed`）：86 次 tracking_loss，raw xy RMSE **7.9 cm**、mapcorr **12.9 cm**，比基线差。
  - **480p + highlight + CLAHE**（`underbody_hlclahe_01_failed`）：到 active 202.7 s 时 raw xy RMSE 约 **3.9 cm**、mapcorr 约 4.7 cm，但 126 次 tracking_loss 且最终恢复超时失败；**highlight only**（`underbody_hl_01_failed`）81 s 即跟踪失败、Stonefish 崩溃；不构成稳定改善。
  - **200 Hz 工业 IMU + 200 Hz 物理**（`underbody_imu200_01`）：completed=true，tracking_loss 65 次；raw xy RMSE **12.0 cm**、mapcorr **5.8 cm**，对比基线 6.1/5.7 cm 无稳定收益。
  - **Echo/Omni 地图平面因子加重**（`underbody_map03_01_failed`，σ 0.3/0.5 m）：跟踪约 160 s 后发生 `scene_contact: collision_storage_crate`，不安全，否决。
  - **CPU 隔离**（`underbody_cpuiso_01_failed`）：Stonefish 崩溃/时钟看门狗失败。
  - **RTAB-Map `Vis/MinInliers=15`**（`underbody_rtab15_01_failed`）：接受/优化了错误回环，mapcorr 恶化到 **16.7 cm**、`map->odom` y 漂到约 1 m；否决。
  - **Echo SonarError 加密采样 stride=4**（`underbody_stride4_01_failed`）：因子约 700 条（vs 约 600），运行 155 s 时 raw 5.4 cm；因 Stonefish -11/时钟失败，无收益证据。
- 离线 Echo 水平扇面 2D 扫描匹配原型（在 `underbody_01` 已录包里复盘，不作为在线结果；原型脚本备份在 `.local/backups/wide-precision-20261221/`）：
  - 从 Echo 图像解码 256 束峰值，投影为二维扫描点，构建二维体素点图，用点-点/点-线 ICP 估计慢变平移漂移修正（固定 VIO 航向/低通），对 raw 轨迹做真值对齐评估：
    - 原始 SVIn2：xy RMSE **6.1 cm**；点-点低通（α=0.015–0.02）：**4.6–4.8 cm**；点-线（本地法线、α=0.02）：**4.7 cm**；
    - 分段看，晚段 120–180 s 从 8.7 cm 降到 **2.9–4.3 cm**，但早段 0–60 s 略变差（3.5→4.1 cm），末段 180–240 s 仍约 5.8–6.3 cm；
  - 结论：Echo 水平扇面确实能提供可用的二维几何约束（尤其对中后段漂移），但简单的增量 ICP/低通修正会引入早段偏置且不能修正 0.8° 级航向漂移，尚未达到在线集成标准；下一步需要把 Echo 扫描作为正式的因子/回环约束（带稳健外点拒绝、固定或可靠估计航向、并与 RTAB/视觉图联合优化），而不是只做平移低通。

### Echo 完整扫描几何约束接入 SVIn2（`--sonar-factors echo-scan`）
- 实现：保留默认 Echo `SonarError` 方向/距离因子，同时打开 Echo-only 完整 256 束扫描的局部 2D 线到地图几何因子：
  - `--sonar-factors echo-scan`；新增 `--echo-scan-sigma`（默认 0.5 m）、`--echo-scan-voxel`（默认 0.12 m）、`--echo-scan-max-age`（默认 2.0 s）参数；
  - 通过已有 `B0_NATIVE_SONAR=1`、`B0_NATIVE_SONAR_MASK=1` 路径把 Echo 图像所有 256 束峰值解码成体素地图；每帧采样最多 24 个端点，拟合局部二维直线并加入点-线 `MapPlaneError` 因子（Huber 1.5），地图只保留最近 2 s 端点。
- 验证（新布局、宽域、原速 1×）：
  - `B0_live_opti_echo_omniscan3d_underbody_echoscan05_01_failed`（σ=0.5 m）：累计约 2.26 万条地图几何因子 + 约 400 条 SonarError 因子；active 约 152.6 s 漂移过大并发生 `scene_contact: collision_storage_crate`；整段 raw xy RMSE **95 cm**、mapcorr **66 cm**，不安全，否决。
  - `B0_live_opti_echo_omniscan3d_underbody_echoscan15_01_failed`（σ=1.5 m）：累计约 2.95 万条地图几何因子 + 约 600 条 SonarError 因子；路线上限约 216.9 s 时因最终跟踪恢复超时失败（69 次 tracking_loss 均恢复后最后一次未恢复）；raw xy RMSE **9.7 cm**、mapcorr **11.8 cm**，比默认 6.1/5.7 cm 更差。
- 结论：当前“局部滑动地图 + 每帧点-线因子”的实现不稳定：地图用同一漂移位姿构建，强权重会把当前位姿拉向自洽但错误的地图（σ=0.5 时已出现 2 m 级漂移并撞箱），弱一些也没有收益；Huber 无法消除这种系统性地图偏置。`echo-scan` 选项保留为实验入口，默认仍使用 `--sonar-factors on`（仅 Echo SonarError），不改变现有安全/验收配置。
