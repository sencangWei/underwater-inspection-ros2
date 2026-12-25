# mapping

建图核心：双目/声纳点云、FLS 自由空间、Omni 侧扫融合、RTAB-Map/OctoMap、planning volume 与 safe-union。只依赖 `contracts`（本层内部用相对导入），不依赖 adapters/仿真/ROS。

## 已迁移

- `volume.py`：`Volume`、`CertifiedSpace`、`FixedDepthSpace`、`EndpointSpace`——三态 `local_ned` 规划体、认证净空（未知视为阻塞）、2D/3D 规划；
- `grid_astar.py`：六连通网格 A* 与连续线段净空检查（`grid_astar`、`segment_to_segment` 等）；
- `sonar_cloud.py`：纯 numpy/scipy 的声纳云端核心——`fan_directions`、`fls_peaks`、`decode_fls`、`pose_values`、`pose_at`、`downsample_into`、`scan_body_points`、`scan_matches_spec`（不含 ROS 导入，在线云节点与旧脚本共用）。

## 迁移备注

- 旧 import 路径 `stage4/volume_planner.py`、`stage4/pipe_underpass.py` 保留为薄兼容层（re-export 到 `b0.mapping.*`）；新代码直接 `from b0.mapping.volume import ...` / `from b0.mapping.grid_astar import ...` / `from b0.mapping.sonar_cloud import ...`。
- `stage3/live_opti_acoustic_cloud.py`（在线点云 ROS 节点）保留在 stage3，纯逻辑已改为调用 `b0.mapping.sonar_cloud`，并保留旧的 legacy 默认参数包装；声纳/视觉融合与 RTAB/OctoMap 导出脚本仍在 stage3（待迁）。
- 验证：`tests/b0/test_planning_core.py`、`tests/b0/test_sonar_cloud_core.py`、`tests/b0/test_sonar_scan_equivalence.py`、`tests/stage3/test_planner3d.py`、`tests/stage3/test_live_opti_acoustic_cloud.py`、`stage4/tests/test_volume_planner.py`。
