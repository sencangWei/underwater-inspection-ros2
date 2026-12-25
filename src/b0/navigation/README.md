# navigation

规划与避障核心：Nav2/A* 规划接口、路线、安全走廊、动态 slab 与路径安全过滤。核心层依赖 `contracts` 与 `b0.mapping`（规划体/认证空间），不依赖 adapters/仿真/ROS。

## 已迁移

- `planner3d.py`：`Planner3D`——在 `CertifiedSpace` 体素格上的联合 3-D A*（深度带、最大坡度、深度偏好、动态阻塞列掩码）。

## 迁移备注

- 旧路径 `stage4/planner3d.py` 保留薄兼容层；`stage3/live_nav2_replanner.py`、`stage3/slab_filter.py` 等 Nav2 replanner/动态 slab 仍在 `stage3`（待迁）。
- 验证：`tests/b0/test_planning_core.py`、`tests/stage3/test_planner3d.py`。
