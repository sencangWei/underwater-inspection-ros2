# localization

状态：active
最后验证：2026-12-21

定位核心：SVIn2/OKVIS 或后续姿态图估计、协方差校准、规范化观测因子接口与声纳/视觉因子插件。只依赖 `contracts`，不依赖 ROS 节点、仿真适配器或真值。

## 负责范围

- `factors/echo_range.py`：Echo 波束-地标唯一关联与距离残差参考实现；
- `compat/legacy_echo.py`：从标准 `SonarScan` 还原旧 native Echo `(range, heading)` 测量；
- `echo_pose_graph.py`：离线/在线 Echo 2D 点提取、关键帧构建、点-线 ICP、回环筛选、SE(2) 姿态图优化和因果在线 `map→odom` 修正（纯 NumPy/SciPy + `contracts`）。

## 不负责

- 不订阅 ROS 话题、不读录包/图像、不使用仿真真值；
- 不是在线 SVIn2/Ceres 求解器；在线集成和重复验证见实验文档。

## 输入/输出契约

- 输入：`b0.contracts.SonarScan`（body FRD 波束方向、距离、强度、可选 `SensorProfile.mount_xyz_m`），以及外部提供的 SE(2) 原始位姿；
- 输出：关键帧点云、ICP 回环测量、`LoopClosure` 边、优化后的 SE(2) 位姿数组（`x_m, y_m, yaw_rad`），以及在线 tracker 的 `EchoMapCorrection`（`stage3_echo_map → stage3_odom` 的 FLU SE(2) 修正）。

## 验证

- 单元测试与回放：`tests/b0`、`experiments/replays/echo_pose_graph_replay.py`；
- 在线 ROS 适配器：`src/b0/adapters/ros2/echo_pose_graph_node.py`（订阅标准 `SonarScan` + provisional odometry，发布隔离的 map→odom TF）；
- 离线/在线因果回放结果与限制：`docs/experiments/20261221_echo_pose_graph_offline.md`；
- 在线宽域 shadow/feedback 验证：`docs/experiments/20261221_echo_pose_graph_online.md`。
