# 20261224 清水方向验收报告（自主导航/建图/规划控制）

状态：completed（第 1–4 项全部完成；第 1 项手动链路见 `20261224_manual_live_chain.md`，全 3D 规划器与多轮重复见 `20261225_full3d_planner_and_repeats.md`）
最后更新：2026-12-25

## 范围

- 场景：B0 清水（`water_jerlov=0.10`，无流），仿真原速 1×；`echo_omniscan3d` 声纳布局（前向 Echo + 机底 Omni port/stbd），SVIn2（双目+IMU+压力+ZUPT+Sonar 几何因子）+ RTAB-Map（MaxNodes=60）+ Echo 位姿图 + 统一 `stage3_map` 帧。
- 判据：任务完成、到点锁存（单点 1 次 / 往返 2 次）、Stonefish 退出 0、tracking_loss、fallback、3D 深度剖面逐段 `CertifiedSpace.edge_free(0.55)` 认证、真值 ATE/RPE（仅离线评估，不反馈控制）。
- 规划体：`evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01/planning_volume_measured.npz`（**纯实测体**：survey_05 native 3D + Echo 自由空间 no-return 4 m，占据 ROR r=0.25 k=60，自由闭运算 5 次；不依赖先验补洞；起点/目标 0.55 m 认证，盲设路径 214/214 覆盖，固定 2.13 m 路径 12.83 m 逐段认证）。

## 运行清单与结果

| run | 配置 | 完成 | loss/恢复 | 到点锁存 | 导航重规划 3D 认证 | 备注 |
|---|---|---|---|---|---|---|
| `sonar_59` | 盲设单点 + 先验体 + 存储验证 | ✅ | 0/0 | `[7.0,-0.2]` | — | raw-on-E 验证 |
| `sonar_60` | 盲设单点 + 先验挤出体 | ✅ | 0/0 | `[7.0,-0.2]` | 37/37 depth_profile=true（当时未加逐段字段） | 13.27 m |
| `sonar_61` | 盲设单点 + 候选实测体（含先验补洞）+ 旧点安全 DP | ✅ | 0/0 | `[7.0,-0.2]` | 15 certified / 10 rejected（西侧竖段 6 段未认证） | 触发逐段认证改造 |
| `sonar_62` | 盲设单点 + 候选实测体 + 逐段认证 DP | ✅ | 0/0 | `[7.0,-0.2]` | **45/45 certified，0 未认证段** | 无 fallback |
| `sonar_63` | `sonar_62` + `--moving-obstacle` | ✅ | 0/0 | `[7.0,-0.2]` | 76/76 certified | 移动障碍轨迹未与路径相交（冒烟） |
| `sonar_64` | 盲设单点 + **纯实测体** | ✅ | 0/0 | `[7.0,-0.2]` | **32/32 certified，0 未认证段** | 1 次 `nav2_base_fallback planning_failures` 后恢复完成 |
| `roundtrip_58` | 往返（旧最终配置） | ✅ | 0/0 | 双锁存 | — | 保持 199.6 s 漂 0.109 m |
| `roundtrip_59` | 往返 + 候选实测体（含先验补洞） | ✅ | 0/0 | 双锁存 | **129/129 certified** | Echo selected 343, RTAB links 33/33 |
| `roundtrip_60` | 往返 + **纯实测体**（有 RTAB 用户闭环） | ✅ | 0/0 | 双锁存 | 92/95（3 次拐角处未出剖面，无未认证段） | 无 fallback |
| `roundtrip_61` | 往返 + 纯实测体 + `--no-echo-pose-graph-rtab-links` | ✅ | 0/0 | 双锁存 | 78/80（2 次未出剖面） | 无 fallback；RTAB links 0 |

统一验收脚本 `tools/score/score_clear_water_runs.py` 汇总 `sonar_57/59/60` 与 `roundtrip_56/58`：`evidence/phase3/clear_water_acceptance_20261224.json`（4/5 PASS；`sonar_57` 仅因停机时 `stonefish_exit=-9` 判失败，为信号终止，不是任务失败）。

## 真值精度（离线，只用真值评估）

| run | ATE(RMSE, 对齐) | ATE(锚定) | ATE max | RPE 1 s | z RMSE | xy RMSE | 去趋势 xy | NEES | yaw RMS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `roundtrip_60`（有用户闭环） | **0.069 m** | 0.101 m | 0.119 m | 0.006 m | 0.039 m | 0.072 m | 0.049 m | 1.35 | 0.78° |
| `roundtrip_61`（无用户闭环） | 0.153 m | 0.157 m | 0.261 m | 0.009 m | 0.112 m | 0.111 m | 0.111 m | 3.75 | 0.19° |

- 工具：新增 `experiments/audits/audit_b0_trajectory_truth.py`（ATE/RPE，2D 刚体 Umeyama 对齐，1 s RPE；容器内未装 `evo`，等价实现）；xy RMSE/NEES/yaw 来自既有 `experiments/audits/audit_svin2_covariance.py`。结果 JSON 在 `evidence/phase3/..._trajectory_truth.json` / `..._covariance.json`。
- 轨迹：`/stage2/feedback/odometry`（pilot 实际使用的 admitted feedback）对 `/bluerov2/odometry` 真值。

## 有/无 RTAB 用户闭环 A/B（`roundtrip_60` vs `roundtrip_61`，其余同配置）

- `roundtrip_60`（sonar_graph，Echo→RTAB 用户闭环开启）：RTAB type-4 链接 60 行，nodes 464；native 3D free 344,039 / occupied 11,369。
- `roundtrip_61`（`--no-echo-pose-graph-rtab-links`）：type-4 链接 0，nodes 458；native 3D free 153,034 / occupied 9,380。
- 收益：ATE 0.153→0.069 m（−55%），z RMSE 0.112→0.039 m，xy RMSE 0.111→0.072 m，NEES 3.75→1.35，RPE 0.009→0.006 m。
- 地图一致性：两轮共同观测体素 130,558 个，状态一致率 **95.6%**；occupied IoU 0.22，free IoU 0.32（`roundtrip_61` 无回环地图明显更小）。

## 地图导出（第 4 项）

- 纯实测规划体 `planning_volume_measured.npz` 经 `tools/export/export_planning_volume_map.py` 导出：`evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01_map_export/`
  - `final_fused_map.ot` / `.bt` / `_occupied.ply`，`ot_readback_exact_counts=true`、`bt_readback_voxel_volume_exact=true`（SHA256 见 `summary.json`）。
- 说明：旧 sonar_60 先验体导出报 `coordinate is not a voxel center`，根因是 NED y 原点半体素偏移，已修复（新生成的盲设先验体可导出）。

## 已知限制/遗留

- `sonar_64` 出现 1 次 `nav2_base_fallback planning_failures`（live slab 伪障碍导致连续 3 次规划失败后回退底图，随后恢复完成）；`roundtrip_60/61` 在拐角处各有 2–3 次重规划没出深度剖面（该时刻路径点无安全 z，直接退回 2D 路径，未发布未认证剖面）。
- 移动障碍：`sonar_63` 只是冒烟；`sonar_65/66` 用 `--moving-crossing` 让障碍真实穿越盲设走廊（详见 `20261224_moving_obstacle_blind.md`）：`sonar_65` live slab 检出→北侧绕行→到点（0 碰撞；绕行段无实测覆盖→无深度剖面）；`sonar_66` 障碍最近 0.50 m 擦过但未检出（FLS 扇面/相机下边缘的垂直覆盖缝隙）。
- 100% 实测体积需在纯实测基础上再补观测（survey_05 已做到起点近场不再依赖先验）；全 3D 规划器已由 joint 3-D A* 替换并通过多轮重复（见 `20261225_full3d_planner_and_repeats.md`；未采用 RRT*/OMPL/BIT* 采样规划器）。
- 第 1 项（手动控制/手动建图接入清水主链路、手动→自动切换）已实现并验证（`manual_smoke_02`、`manual_auto_01/02`），见 `20261224_manual_live_chain.md`；`goal_preview` 的 `/route` 尚未适配 live 地图。
- EVO 未安装；用 `audit_b0_trajectory_truth.py` 的 ATE/RPE 等价指标（如需 evo_ape/evo_rpe，可先导出 TUM 轨迹再补跑）。
