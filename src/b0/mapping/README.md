# mapping

建图核心：双目/声纳点云、FLS 自由空间、Omni 侧扫融合、RTAB-Map/OctoMap、planning volume 与 safe-union。只依赖 `contracts`（本层内部用相对导入），不依赖 adapters/仿真/ROS。

## 已迁移

- `volume.py`：`Volume`、`CertifiedSpace`、`FixedDepthSpace`、`EndpointSpace`——三态 `local_ned` 规划体、认证净空（未知视为阻塞）、2D/3D 规划；
- `grid_astar.py`：六连通网格 A* 与连续线段净空检查（`grid_astar`、`segment_to_segment` 等）。

## 迁移备注

- 旧 import 路径 `stage4/volume_planner.py`、`stage4/pipe_underpass.py` 保留为薄兼容层（re-export 到 `b0.mapping.*`）；新代码直接 `from b0.mapping.volume import ...` / `from b0.mapping.grid_astar import ...`。
- 声纳/视觉点云与 RTAB/OctoMap 融合仍在 `stage3`（待迁）。
- 验证：`tests/b0/test_planning_core.py`、`tests/stage3/test_planner3d.py`、`tests/stage3/test_native_3d_plan.py`、`stage4/tests/test_volume_planner.py`。
