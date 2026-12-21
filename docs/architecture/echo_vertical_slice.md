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

## 范围与限制

- 新 subscription 已能真实订阅 Stonefish Echo 图像、调用 `on_scan` hook，并发布 `b0_msgs/SonarScan` 标准内部话题；live shadow 中消费者已验证能收到每一帧；
- 新 factor 和 compat 层是 Python 参考/黄金实现，还没有接入 Ceres/SVIn2 在线求解器；
- 旧 `stage3` 入口默认行为完全未改；
- 还没有替换 `stage3/live_opti_acoustic_cloud.py` 的在线点云节点；
- 下一步可以评估把在线 point cloud/mapping 或 localization 的 Echo 消费者切到标准 SonarScan 话题，同时保留旧路径 A/B 和回滚开关。
