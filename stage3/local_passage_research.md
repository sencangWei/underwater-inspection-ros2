# B0 清水无流局部避障调研

适用范围为 ROS 2 Humble、固定深度、无 DVL/USBL。四角测距仅用于避障。当前是设计评审，未切换在线控制器。

## 先分清两次试验

第 63 轮的 12 秒在线日志有 44 次规划，控制记录中 49 次 FRONT_UNKNOWN、1 次 STEREO_AGE，GO 为 0。后来用四向检查回放控制器读过的 36 个不同地图时间戳，四向窗口的 blocked 最大值都是 0。前方窗口中确认自由的格子占比最高 9.82%，其他三向最高 0%。这是检查窗口内的体素比例，不能解释为整个视场没有回波。回放无法说明改变动作后的观测。

原始证据在 evidence/phase3/dual-piers-20261212/trials/site59/research51/local_trials/ 下的 B0_svin2_rear_pillar_survey_63/local_audit.json 和 B0_svin2_rear_pillar_survey_63_directions.json。

## 开源对照

- [Nav2 Humble 配置](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml) 的全局地图追踪未知，NavFn 允许搜索穿过未知。局部滚动地图 3 m × 3 m、5 Hz，控制 20 Hz。局部沿用 [track_unknown_space 默认 false](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/costmap_2d_ros.cpp)，这项建模假设不能当作水下自由观测。DWB 示例的横移速度上下限均为零。
- [DWB](https://github.com/ros-navigation/navigation2/blob/humble/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp) 生成候选轨迹并逐项打分。[MPPI](https://github.com/ros-navigation/navigation2/tree/humble/nav2_mppi_controller) 支持 Omni，可作为后续对照。两者均需验证 ROV 的惯性和跟踪误差。[Collision Monitor](https://github.com/ros-navigation/navigation2/tree/humble/nav2_collision_monitor) 在速度命令下游独立处理减速、预计碰撞时间和停车。
- [Rover BendyRuler](https://github.com/ArduPilot/ardupilot/blob/52bed8d542003c4767fea21b0f5a78fe864a377f/libraries/AC_Avoidance/AP_OABendyRuler.cpp) 搜索多个方向，从候选终点再看一步，保留绕行方向偏好。可借鉴方向选择，不能假定盲区没有障碍，也不能直接当成 ArduSub 插件。
- [EROAS](https://github.com/AIRLabIISc/EROAS) 用前视声呐找通道，结合短期障碍记忆与独立安全过滤。[论文](https://arxiv.org/html/2411.05516v1) 中的水平视场和俯仰扫描不同于本项目竖扇。单帧竖扇不能判断左右通道。

## 建议的最小对照实验

1. 保留 SVIn2、三维概率图、全局路线和推力控制。先在隔离仿真并行记录候选速度，不向推进器下发。以当前四方向逻辑为基线，比较 DWB 全向采样与两段前瞻。选取前方局部子目标，终点落在障碍内时重新选点。
2. 将双目与声呐的有效射线、最近障碍、观测时间和盲区分开记录。未知可影响选路。新进入且缺少证据的空间需要补观测。不得把无回波直接写成自由。启动时若连转身扫过的包络也未验证，需有明确下水净空条件或额外近场观测。
3. 由当前速度、控制延迟、制动响应和漂移预测各候选的机体扫掠范围。排除碰撞轨迹，在剩余轨迹中比较进度、净空、回线、速度变化与换边。四角量程从安装点算，按波束扇区和接近速度检查，独立保留紧急制动。未标定前不缩短保护距离。
4. 分开验证空水启动、单侧绕柱回线、两柱通道、突发近障、完全封闭与传感器过期。记录首次有效推进时间、目标完成率、接触次数、最小净空、换边次数、停驶原因、感知到推力延迟 P95。真值仅用于事后评分。通过后再评估变深绕障和 Jetson 性能。
