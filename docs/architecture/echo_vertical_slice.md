# Echo 垂直切片（contracts + adapter + 参考因子插件）

状态：active（第一步，尚未替换旧在线链路）  
最后验证：2026-12-21

## 数据流

```text
Stonefish Echo image (256 bins x 256 beams)
  -> b0.adapters.sim_stonefish.echo_adapter.decode_echo_image/decode_echo_message
  -> b0.contracts.SonarScan (+ SensorProfile)
  -> b0.localization.factors.EchoRangeFactorPlugin.evaluate
  -> tuple[SonarRangeResidual, ...]
```

## 新增文件

- `src/b0/contracts/sensor_profile.py`：`SensorProfile`，Echo 几何/量程/频率/mount 描述；
- `src/b0/contracts/observations.py`：`SonarScan`，body FRD 波束方向、距离、强度、时间戳；
- `src/b0/contracts/sonar_factor.py`：`EchoRangeConfig`、`SonarRangeResidual`；
- `src/b0/adapters/sim_stonefish/echo_adapter.py`：Echo 图像解码、方向计算、ROS Image-like 消息读取；
- `src/b0/localization/factors/echo_range.py`：Echo 波束-地标唯一关联与距离残差参考实现；
- `tests/b0/`: 契约、解码、因子插件测试（9 项）。

## 验证

```bash
PYTHONPATH=src python3 -m pytest -q tests/b0
```

当前结果：`9 passed`。

额外与旧 `stage3` 解码器（`stage3.live_opti_acoustic_cloud.fls_peaks`）在同一随机 256×256 Echo 图像上逐束比较：

- body 方向最大差：`3.55e-15`；
- 有效波束掩码差：`0`；
- 距离最大差：`3.55e-15`。

## Stonefish Echo 订阅接入

- `src/b0/adapters/sim_stonefish/echo_node.py`：
  - `StonefishEchoSubscription` 订阅 `/bluerov2/optical_acoustic_fls/image`，调用 `decode_echo_message` 输出 `SonarScan`；
  - 支持 `on_scan` 回调作为 localization 兼容/核心层入口；
  - CLI 可用 `python3 -m b0.adapters.sim_stonefish.echo_node --trace <jsonl>` 记录逐帧摘要；
  - `tests/b0/test_echo_node.py` 用真实 ROS2 publisher/subscriber 做冒烟，通过。
- `src/b0/localization/compat/legacy_echo.py`：
  - `to_legacy_echo_measurements(scan)` 从 `SonarScan` 还原旧 native Echo `SonarError` 的每 8 束采样、强度/量程门限和 `(range, heading)` 测量；
  - 让旧路径兼容层可以消费新契约，不需要改 C++ 代码。
- `experiments/replays/golden_echo_replay.py`：
  - 离线读取录包并逐帧比较新 adapter/contract 与旧 Stonefish Echo 解码器；
  - 已对 `B0_live_opti_echo_omniscan3d_underbody_01/raw` 全部 **2391 帧** 运行：

| 项目 | 结果 |
|---|---:|
| 总有效波束 | 280,937 |
| body 方向最大差 | 2.22e-16 |
| 距离最大差 | 1.78e-15 m |
| 有效掩码差异 | 0 |
| 旧 SonarError 测量总数 | 35,165 |
| 测量帧数不一致 | 0 |
| 测量距离/航向最大差 | 1.78e-15 m / 2.22e-16 rad |
| passed | true |

汇总文件：`evidence/phase4/echo_golden_replay_20261221.json`。

## 在线 Shadow 模式验证

- `stage3/run_b0_live_opti_acoustic.py` 新增 `--echo-shadow`：在原有 `opti_acoustic`/RTAB/SVIn2 链路旁并行启动新 `echo_node.py`，不发布/不修改任何旧话题；
- `echo_node.py` 增加逐帧接收/解码计时、源时间戳回归检查、吞吐/延迟分位数和 `--summary` 输出；
- 实际宽域运行：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_shadow_02_failed`（shadow 进程退出 0；整体轮次末尾因 pilot 跟踪恢复超时失败，不是 shadow 节点问题）。

| 项目 | 结果 |
|---|---:|
| Shadow 收到 Echo 帧 | **2418** |
| 录包 Echo 帧 | **2418** |
| 缺帧 / 多帧 | **0 / 0** |
| 与录包时间戳顺序一致 | **true** |
| 首/末源时间戳 | 120.670434 s / 365.840434 s（与录包一致） |
| 有效波束 | **280,045** |
| 兼容层旧 SonarError 测量 | **35,012** |
| 解码错误 / 时间戳回归 | **0 / 0** |
| 平均墙钟吞吐 | **9.966 Hz** |
| 接收间隔 P50/P95/P99 | 99.19 / 113.87 / 117.84 ms |
| 启动后 >200 ms 接收间隔 | **0 次** |
| 解码耗时 P50/P95/P99/max | 0.364 / 0.567 / 0.662 / 1.058 ms |
| 原 cloud 节点 `fls_received` | **2418**（与 shadow 一致） |

汇总文件：`evidence/phase4/echo_shadow_validation_20261221.json`。

## on_scan Hook 与标准 SonarScan 话题

- 新增 ROS 2 接口包 `src/b0_msgs/`：
  - `b0_msgs/msg/SensorProfile.msg`
  - `b0_msgs/msg/SonarScan.msg`
  - 构建脚本：`tools/build/build_b0_msgs.sh`（`colcon build --packages-select b0_msgs --merge-install --install-base install --base-paths src`）
- `echo_node.py` 现在：
  - 每帧调用 `on_scan(scan)` hook（localization 兼容/核心层入口）；
  - 发布标准话题 `/b0/sensors/sonar/echo/scan`，类型 `b0_msgs/msg/SonarScan`；
  - 提供 `scan_to_ros_message` / `ros_message_to_scan` 契约双向转换；
  - `summary` 增加 `scan_topic`、`published_scans`。
- `src/b0/adapters/ros2/scan_codec.py` 提供 `to_ros_message` / `from_ros_message`；
- `src/b0/adapters/ros2/echo_scan_consumer.py` 提供标准话题消费节点，订阅 `/b0/sensors/sonar/echo/scan`，重建 contract `SonarScan`，调用 `to_legacy_echo_measurements` 兼容 hook，并记录接收/回调时间；
- `tests/b0/test_echo_node.py` / `tests/b0/test_echo_scan_consumer.py` 验证：
  - 真实 ROS2 publisher 发布 Echo 图像；
  - 新节点调用 `on_scan`；
  - 标准话题接收成功，header stamp/frame、profile、四个数组长度和往返转换字段正确；
  - 消费节点能重建 `SonarScan` 并产生兼容测量；
  - `tests/b0` 共 **12 passed**。

## Live Shadow 标准话题消费验证

- 运行：`evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_shadow_04`（`--echo-shadow --echo-scan-consumer`，宽域、原速 1×）；
- 整轮 **`completed=true`**，`capture_complete=true`，tracking_loss 28 次均恢复，所有进程正常退出（`svin2=-6` 为正常关闭）。

| 项目 | 结果 |
|---|---:|
| 生产者收到 Echo / 发布 SonarScan | **2330 / 2330** |
| 标准话题消费者收到 SonarScan | **2330** |
| 消费/生产时间戳一致 | **true** |
| 缺帧 / 多帧 | **0 / 0** |
| 与录包 Echo 帧数/时间戳一致 | **2330 / 2330，完全相同顺序** |
| 原 cloud 节点 `fls_received` | **2330** |
| 生产者有效波束 / 兼容测量 | 270,442 / 33,801 |
| 消费者有效波束 / 兼容测量 | 270,442 / 33,801（完全一致） |
| 解码错误 / 时间戳回归 | 0 / 0（生产者和消费者） |
| 平均墙钟吞吐 | **9.966 Hz** |
| 接收间隔 P50/P95/P99 | 98.90 / 113.92 / 117.29 ms |
| 启动后 >200 ms 间隔 | **0 次**（仅启动阶段 785.8 ms 一次） |
| 生产者解码耗时 P50/P95/max | 0.360 / 0.573 / 1.223 ms |
| 消费者回调耗时 P50/P95/max | 0.086 / 0.133 / 0.298 ms |

汇总文件：`evidence/phase4/echo_scan_topic_validation_20261221.json`。

## 在线 Echo mapping 消费者切换到标准 SonarScan 话题的 A/B

- `live_opti_acoustic_cloud.py` 新增 `--echo-scan-topic`：设置后订阅 `b0_msgs/SonarScan` 并重建 body 点云，默认仍直接订阅原始 Echo Image；
- `run_b0_live_opti_acoustic.py` 新增 `--echo-scan-source {image,scan}`（默认 `image`）；`scan` 模式自动启动标准 SonarScan producer，不需要手工起节点；
- A/B 条件：宽域、原速 1×、`echo_omniscan3d`、`sonar-factors on`、工业 IMU、calibrated covariance、octomap-raytracing、record-truth。

| 项目 | A：raw Image | B：标准 SonarScan 话题 |
|---|---:|---:|
| 轮次 | `..._scanab_image_01` | `..._scanab_scan_01` |
| completed | **true** | **true** |
| tracking_loss / recovery | 82 / 82 | 55 / 55 |
| raw xy RMSE | **6.5 cm** | **12.1 cm** |
| raw xy max / end | 15.5 / 11.4 cm | 25.2 / 23.8 cm |
| raw z RMSE / end | 2.2 / 4.1 cm | 5.6 / 14.5 cm |
| mapcorr xy RMSE | **5.0 cm** | **7.7 cm** |
| mapcorr xy max / end | 18.8 / 2.4 cm | 24.2 / 7.1 cm |
| mapcorr z RMSE / end | 2.0 / 0.9 cm | 4.8 / 4.6 cm |
| `fls_received` / `fls_integrated` | 2474 / 2451 | 2399 / 2379 |
| `fls_endpoints` | 281,009 | 279,220 |
| `fused_published` | 351 | 341 |
| Echo 消费进程退出码 | 0 | 0（producer 2399 帧 / 2399 published，decode errors 0） |

- 功能一致性：scan 臂 producer 发布 2399 帧，cloud 节点 `fls_received=2399`；producer 有效波束 281,387，cloud `fls_endpoints=279,220`，差值与 20 帧 `fls_without_pose` 对应；非空 Echo/融合地图正常发布。
- 结论：标准 `SonarScan` 话题切换已在在线 Echo mapping 链路跑通，旧 Image 路径仍保留为默认和回滚；这一组单次 A/B 的漂移差异（scan 臂更差）伴随 tracking_loss 55 vs 82 等运行波动，不能归因于话题切换本身，需要多组重复 A/B 才能比较精度。
- 汇总文件：`evidence/phase4/echo_scan_source_ab_20261221.json`。

### 重复 A/B（3 组完整完成）

- 完整配对的 3 组：pair1 = `image_01`/`scan_01`，pair2 = `image_04`/`scan_04`，pair3 = `image_05`/`scan_07`；
- 额外尝试 `image_02`、`image_03`、`scan_05`、`scan_06` 因仿真崩溃/跟踪恢复超时未完成，不纳入统计；每组均原速 1×、宽域、相同配置。

| 指标 | Image 均值 ± 标准差 | SonarScan 均值 ± 标准差 | Scan - Image 配对差均值 ± 标准差 |
|---|---:|---:|---:|
| raw xy RMSE | 7.27 ± 0.76 cm | 9.80 ± 2.01 cm | +2.53 ± 2.76 cm |
| mapcorr xy RMSE | 6.87 ± 1.33 cm | 6.37 ± 2.17 cm | -0.50 ± 3.10 cm |
| raw z RMSE | 3.63 ± 2.10 cm | 3.43 ± 1.54 cm | -0.20 ± 3.07 cm |
| mapcorr z RMSE | 3.43 ± 2.17 cm | 2.93 ± 1.38 cm | -0.50 ± 3.30 cm |
| tracking_loss 次数 | 63.7 ± 25.9 | 56.0 ± 3.7 | -7.7 ± 29.5 |

- 结论：3 组中 raw xy 的均值 scan 臂高约 2.5 cm，但配对差标准差约 2.8 cm，且单轮 tracking_loss 在 27–82 之间波动；mapcorr xy 均值反而略低 0.5 cm，差异同样被波动覆盖。**目前数据不足以认为标准话题路径改变了定位精度**；可认定为功能等价、稳定性仍在同一波动范围，默认继续保留 Image 路径。
- 汇总文件：`evidence/phase4/echo_scan_source_ab_repeats_20261221.json`。

## SVIn2 native Echo 消费端迁移到标准 SonarScan 话题

- 原生 `stage3/native_sonar` 增加 `B0_SVIN2_ECHO_SCAN=1` 模式：
  - `Subscriber.cpp` 订阅 `/b0/sensors/sonar/echo/scan`（`b0_msgs/SonarScan`），不再订阅 Echo 原始图像；
  - `feed_echo_sonar_scan`：用标准消息数组复现旧 stride-8 波束采样/强度量程门限，送入 `SonarError`；
  - `push_echo_scan`：把标准消息转成 native map factor 的 Ping 点（Omni 仍暂用原始图像）；
  - `build.py` 链接 `b0_msgs` 生成库，并加入 `install/lib` rpath；
- `run_b0_live_opti_acoustic.py` 新增 `--echo-sonar-source {image,scan}`（默认 `image`）；
  - `scan` 模式自动启动 Echo 标准话题 producer，并向 SVIn2 注入 `B0_SVIN2_ECHO_SCAN=1`；
- 短程 contour survey 验证：
  - scan 模式 `B0_live_opti_echo_omniscan3d_svin2_scan_short_01`：completed=true，tracking_loss 6 次均恢复；`fls_received=694`，`fls_endpoints=60,993`，SonarError 因子日志达到 **200**；raw/mapcorr xy RMSE 1.9 cm；
  - image 对照 `..._svin2_scan_short_image_01`：completed=true，tracking_loss 3 次均恢复；`fls_received=688`，`fls_endpoints=60,212`，SonarError 因子日志达到 **300**；raw/mapcorr xy RMSE 2.5 cm；
  - 宽域早期尝试 `svin2_scan_01/02` 曾被 Stonefish -11/clock watchdog 中断；随后完整宽域轮 `B0_live_opti_echo_omniscan3d_svin2_scan_wide_01` 已跑通：
    - `completed=true`，`capture_complete=true`，tracking_loss 44 次全部恢复，`task_finished=true`；
    - `echo_sonar_source=scan`，`echo_scan_source=image`，`sonar_factors=echo`；
    - SonarError 因子日志达到 **600**；
    - publisher 发布 2377 帧 / 2377 个 SonarScan，cloud `fls_received=2377`，`fls_integrated=2355`，`fls_endpoints=273,834`；
    - raw xy RMSE **9.2 cm**（max 22.7 / end 22.7 cm）、z RMSE 2.6 cm；mapcorr xy RMSE **6.2 cm**（max 19.0 / end 3.9 cm）、z RMSE 2.2 cm。
- 汇总文件：`evidence/phase4/echo_svin2_scan_migration_20261221.json`。

### SVIn2 Echo 消费端重复 A/B（3 组完整宽域）

- 配对：pair1 = `svin2_ab_image_01c` / `svin2_scan_wide_01`；pair2 = `svin2_ab_image_02b` / `svin2_ab_scan_02`；pair3 = `svin2_ab_image_03` / `svin2_ab_scan_03`；
- 额外尝试 `image_01`、`image_01b`、`image_02` 因 Stonefish -11 或跟踪恢复超时不计入；
- 每组均宽域、原速 1×、`echo_scan_source=image`、`sonar_factors=on`，仅切换 `--echo-sonar-source {image,scan}`。

| 指标 | Image 均值 ± 标准差 | SonarScan 均值 ± 标准差 | Scan − Image 配对差均值 ± 标准差 |
|---|---:|---:|---:|
| raw xy RMSE | 5.83 ± 1.91 cm | 9.57 ± 3.48 cm | +3.73 ± 4.40 cm |
| mapcorr xy RMSE | 6.23 ± 0.05 cm | 7.23 ± 2.36 cm | +1.00 ± 2.32 cm |
| raw z RMSE | 2.23 ± 0.29 cm | 2.20 ± 0.86 cm | −0.03 ± 1.11 cm |
| mapcorr z RMSE | 1.97 ± 0.54 cm | 2.03 ± 0.70 cm | +0.07 ± 1.18 cm |
| tracking_loss 次数 | 33.0 ± 11.0 | 42.7 ± 5.8 | +9.7 ± 8.3 |

| 配对 | Image raw/mapcorr xy | Scan raw/mapcorr xy | Image/Scan tracking_loss | Image/Scan 因子日志 |
|---|---:|---:|---:|---:|
| pair1 | 3.3 / 6.2 cm | 9.2 / 6.2 cm | 46 / 44 | 700 / 600 |
| pair2 | 7.9 / 6.2 cm | 5.5 / 5.0 cm | 34 / 49 | 600 / 600 |
| pair3 | 6.3 / 6.3 cm | 14.0 / 10.5 cm | 19 / 35 | 700 / 500 |

- 功能一致性：每个 scan 臂 publisher 发布帧数均等于 cloud `fls_received`（2377 / 2387 / 2355），解码错误 0、时间戳回归 0；因子日志 500–600 与 image 臂 600–700 同量级。
- 结论：3 组中 scan 臂 raw xy 均值高约 3.7 cm（配对差标准差 4.4 cm），mapcorr xy 高约 1.0 cm（标准差 2.3 cm），tracking_loss 略多；但单组方向不一致（pair2 scan 更好）。**目前不能认定标准话题路径提升了精度，反而有轻微变差趋势；默认继续保留 `image` 路径，不切换。**
- 汇总文件：`evidence/phase4/echo_svin2_scan_ab_repeats_20261221.json`。

## Echo 关键帧姿态图与统一 stage3_map frame（2026-12-21）

- 核心模块 `src/b0/localization/echo_pose_graph.py`：从 `SonarScan` 提取 2D body 点、构建关键帧、点-线 ICP、回环筛选、SE(2) 姿态图优化和因果在线 `EchoPoseGraphOnline`（纯 NumPy/SciPy + contracts，不依赖 ROS/仿真/真值）；
- 融合核心 `src/b0/localization/map_frame_fusion.py`：把 RTAB 与 Echo 的 `map→odom` 估计按同一初始 odom gauge 融合成单个 SE(2) 修正，带源合理性、RTAB 单步跳变、两源分歧门限；
- 在线 ROS 适配器：
  - `echo_pose_graph_node.py` 订阅标准 `/b0/sensors/sonar/echo/scan` 和 `/stage3/provisional/odometry`，在 `/stage3/echo_pose_graph/map_to_odom` 发布自己的 `stage3_map → stage3_odom` 估计（仅作为融合输入，不直接接入 TF 树）；
  - `unified_map_tf_node.py` 订阅 RTAB 私有 TF（`/stage3/rtab_tf`）和 Echo 修正，向 `/stage3/live_tf` 发布唯一 canonical `stage3_map → stage3_odom`；
  - mapping cloud、Nav2 replanner、planning base map/volume、nav route 和 pilot map feedback 都读取 `/stage3/live_tf` 的 canonical `stage3_map`，不再各有独立修正源；
- `stage3/run_b0_live_opti_acoustic.py`：`--echo-pose-graph` 现在启用统一 `stage3_map` 模式（Echo 节点 + 统一 TF 节点，RTAB TF 重映射到 `/stage3/rtab_tf`）；`--echo-pose-graph-feedback` 把 canonical 修正接入 pilot admitted pose；`--map-fusion-echo-weight` 默认 0.5；`stage3/run_b0_live_rtabmap.py` 的 `mapping_jobs` 支持 RTAB TF 私有话题；
- `experiments/replays/echo_pose_graph_replay.py` 在 `underbody_01` 的 2308 帧 Echo 和 461 个关键帧上同时评估离线姿态图和在线因果轨迹，选出 150 条回环边（在线与离线回环集合完全一致）；
- 统一使用 raw 前 120 s 对齐后：离线 xy RMSE **6.126 → 3.551 cm**、末端 xy **7.961 → 2.865 cm**、yaw RMSE **0.308° → 0.297°**、末端 yaw **0.467° → 0.152°**；在线因果 xy RMSE **4.034 cm**、末端 xy **2.865 cm**、yaw RMSE **0.292°**、末端 yaw **0.152°**；
- 回环 ICP 航向 P90 约 1.37°，比 raw 相对航向 0.89° 更差，因此默认 `use_loop_yaw=false`：回环只作为平移约束，航向只用 ICP 一致性门限筛选；
- 在线统一 frame 验证（原速 1×）：
  - 最新代码短程 Nav2/规划 `B0_live_opti_echo_omniscan3d_unified_nav_03`：`completed=true`，5 次 tracking_loss 全部恢复；统一 TF 发布 989 次（RTAB-only 899、fused 90），Echo 93 关键帧/6 回环/92 修正发布，门限拒绝 0；Nav2 33 次请求/33 accepted/29 SUCCEEDED，pilot 收到 26 次路径更新并完成；raw vs 统一修正 xy RMSE 2.210 → 2.500 cm、末端航向 0.451° → 0.449°；
  - 长程 completed 记录 `unified_02` 用最新融合规则离线重放：旧节点曾受 RTAB 0.48 m / 5.1° 坏修正影响（xy max 32.8 cm、yaw max 5.96°），最新跳变/源门限重放将 xy max/yaw max 压到 19.3 cm / 1.27°，raw xy RMSE 8.803 → 7.858 cm；
  - 其他宽域尝试中 `unified_02` 完成，`unified_01/03/04/05/06` 因仿真 tracking_loss 恢复超时或 survey_clock_watchdog 未完成，不作为完成验收；
  - 后续稳定环境 3 组宽域重复 A/B（基线 `uf_baseline_07` + 3 对 default/unified）：所有计入运行 completed=true；unified 的 Echo 回环 132/144/151、统一 TF fused 1577/1572/1633、RTAB 跳变门限 555/1038/600、源门限拒绝 0；同 run 内 mapcorr−raw 的 xy RMSE default +1.24±0.44 cm、unified −1.52±0.66 cm，unified 相对 default 配对收益 −2.77±0.66 cm；详见 `docs/experiments/20261221_unified_frame_ab_repeats.md`；
- `tests/b0` 现有姿态图、在线 tracker、融合核心和统一 TF 节点测试；详细记录见 `docs/experiments/20261221_echo_pose_graph_offline.md`、`docs/experiments/20261221_echo_pose_graph_online.md` 和 `docs/experiments/20261221_unified_map_frame.md`。
- 新布局 planning volume 与动态 Nav2 闭环（2026-12-22）：用 `--rtabmap-memory-thr 0 --rtabmap-time-thr 0` 的宽域/分支/分段/全扫描 4 轮新布局完整图，Echo 自由空间 + Omni port/stbd 占据端点融合得到 `plan_multi_04_omni`（free 925,790 / occupied 46,921 / certified 22,134 / safe-union 2,832，主连通 2,819，起点目标同分量）；静态 Nav2 探测 115 点/8.058 m 走南侧分支；动态障碍闭环 `B0_live_opti_echo_omniscan3d_plan_dynamic_01` completed=true、5 次 tracking_loss 全部恢复、Nav2 48 请求 43 成功、pilot 41 次深度剖面路径更新并到达目标；修复 `fuse_fls_free_space.py` 缺少 `SUSPECT` 导入；详见 `docs/experiments/20261222_new_layout_planning_dynamic_nav.md`。

## 范围与限制

- 新 subscription 已能真实订阅 Stonefish Echo 图像、调用 `on_scan` hook，并发布 `b0_msgs/SonarScan` 标准内部话题；live shadow 中消费者已验证能收到每一帧；
- 在线 Echo mapping 节点可选切到标准 `SonarScan` 话题，3 组重复 A/B 功能链已跑通；默认仍是原始 Image 路径，保留回滚；
- SVIn2 native Echo 消费端已实现标准话题模式，短程与完整宽域均完成验证；3 组宽域重复 A/B 未显示收益，默认仍为 `--echo-sonar-source image`；Omni 原生输入仍未迁移；
- 新 factor 和 compat 层是 Python 参考/黄金实现，还没有接入 Ceres/SVIn2 在线求解器；Echo 姿态图与 RTAB 已在 `--echo-pose-graph` 显式开启时统一到 `stage3_map`，但仍是 TF/修正级融合，尚未把 Echo 回环直接写入 RTAB/SVIn2 图或重融 OctoMap，默认关闭。
