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

## 范围与限制

- 新 subscription 已能真实订阅 Stonefish Echo 图像并输出 `SonarScan`，但还没有发布标准/自定义 `SonarScan` ROS 话题，也没有替换 `stage3/live_opti_acoustic_cloud.py` 的在线点云节点；
- 新 factor 和 compat 层是 Python 参考/黄金实现，还没有接入 Ceres/SVIn2 在线求解器；
- 旧 `stage3` 入口默认行为完全未改；
- 下一步是把 `StonefishEchoSubscription` 与旧在线 cloud 节点并行挂接（shadow 模式），确认实时吞吐/时间戳与旧路径一致后，再切换默认入口。
