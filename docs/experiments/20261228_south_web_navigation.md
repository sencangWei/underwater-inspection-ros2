# 南侧三维覆盖与自动导航复测（2026-12-28）

### 条件与地图

B0 清水仿真，原速 1×。通过网页 HTTP 接口下发地图坐标 (4, -2.5)，锁存 12 秒后改选 (1.2, 0)。采用 Nav2 水平规划与动态规划深度剖面，SVIn2 闭环。真值仅用于离线核对。以下轮次在 evidence/phase3 下，名称统一以 B0_live_opti_echo_omniscan3d_ 开头。

- survey_05 的实测规划体在该点 local_ned (4, 2.5) 的 1.5–3.5 m 深度带全部未知。旧分支测绘的候选路径过于靠近底图禁区。
- south_sweep_01 前视多站扫测 103.16 s，零失锁。站位见本轮 config_snapshot/live_opti_acoustic_wide_survey.py。由 stage3/run_native_3d_plan.py 解码末帧 OctoMap，再由 stage3/fuse_fls_free_space.py 融合 Echo FLS（无回波范围 4 m、至少两票）。本机复算脚本 .local/tmp/process_south.sh。
- python3 tools/build/merge_b0_south_sweep.py 使用 blind_survey_05_measured_volume_01/planning_volume_measured.npz 与 south_sweep_01_fls/planning_volume.npz。两份数据同场景同 NED 格点，分辨率 0.06 m。南侧数据先做 0.25 m 半径、60 邻点过滤，再做一次 6 邻域闭运算。闭运算含推断的自由格，未将全部未知区视为空闲。合并保留原占据格，新增 3121 个占据格和 201580 个自由格。脚本重建与运行快照逐格一致。
- scripts/handoff/manual-accept.sh 优先选用 south_sweep_01_merged/planning_volume_measured.npz，缺失时回到旧实测体。录包和地图仅保留在 B0 本地。新机器只拉代码无法复现南侧覆盖。启动前使用新轮次名，避免覆盖同名证据。

### 对比与验收

| 轮次 | 变化 | 实测结果 |
|---|---|---|
| manual_accept_web_04 | 只更新规划体 | 去程 16 条成功规划均通过认证，但有 2 次重规划失败。真值到静态禁区栅格最小间距 0.42 m，出现过冲。 |
| manual_accept_web_05 | 自动接管时清除移动前视目标产生的水平积分累积 | Nav2 配置响应超时，人工激活仿真 planner_server 后完成去程。最小间距 0.60 m。 |
| manual_accept_web_06 | 深度选择增加认证边界 0.25 m 内的软惩罚，仍逐段硬检查 | 无人工干预，任务完成，0 失锁、0 回退。点选后去程 24/24、回程 21/21 规划通过认证。点选前默认目标有一次规划失败，随后自行恢复。 |

web_06 从自动接管至 task_finished，按 /bluerov2/odometry 消息原始时间戳换算 local_ned (world_x + 5.15, world_y, depth)，14160 个位置与 14159 条相邻线段均通过该轮静态规划体 CertifiedSpace(0.55) 检查。真值轨迹到静态底图禁区格中心最小间距 0.638 m，此距离和物理表面距离不同。

| 网页目标 | 路径就绪到锁存 | 锁存时水平真值误差 | 10 秒后误差 |
|---|---:|---:|---:|
| (4, -2.5) | 46.24 s | 0.139 m | 0.077 m |
| (1.2, 0) | 40.08 s | 0.097 m | 0.160 m |

仅验证这两个清水目标。第二点保持仍有偏差。历史时钟问题、web_05 的生命周期超时和 SVIn2 收尾 -6 仍需独立排查。相关回归 48 项通过。全量 tests/stage3、tests/b0 结果为 993 通过、1 跳过、2 失败。两项失败在改动前文件上同样复现，分别缺 off-gate.json 和测试快照 svin2-application.yaml。
