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
