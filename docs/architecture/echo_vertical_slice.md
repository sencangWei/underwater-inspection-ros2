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

## 范围与限制

- 新 adapter 目前是纯解码适配器，没有替换 `stage3/live_opti_acoustic_cloud.py` 的 ROS 订阅节点；
- 新 factor 是 Python 参考/黄金实现，还没有接入 Ceres/SVIn2 在线求解器；
- 旧 `stage3` 入口默认行为完全未改；
- 下一步是在不破坏旧入口的前提下，把 Stonefish Echo 订阅接到新 adapter，并让 localization 的兼容层消费 `SonarScan`，做一次真实录包 golden replay。
