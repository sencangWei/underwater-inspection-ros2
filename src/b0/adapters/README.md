# adapters

外部适配器：`sim_stonefish`、`ros2`、`logging` 等，负责把仿真或真实传感器/执行器转换为 `contracts` 观测与命令，不写算法逻辑。

- `sim_stonefish/`：Echo/OmniScan3D 仿真适配器与 scan 发布节点、YAML 布局 profile 加载（`sonar_layout_config.py`）；
- `ros2/`：scan 编解码（`scan_codec.py`）、Echo 消费端、Echo 位姿图节点、统一地图 TF 节点、Nav2 replanner 节点（`nav2_replanner_node.py`）、canonical pilot 节点（`pilot.py`，从 phase2 冻结快照迁入，stage3 参考模块从该处 `import pilot`）；
- 纯算法保持在各核心层（`b0.control` 的 station_hold/horizontal_dob/approach_speed_guard/rolling_motion 等），ROS 节点只做订阅/发布与组合。
