# tools/export

离线地图/点云导出工具（不属于运行时主链路）：

- `export_planning_volume_map.py`：把 `local_ned` 规划体导出为 OctoMap `.ot/.bt` 与占据 PLY（调用 `stage3/export_octomap_volume.cpp` 在容器 runtime 内编译）；
- `export_b0_octomap_3d.py`：从封存 replay 导出原生 ColorOcTree 与观测叶节点（调用 `stage3/export_octomap_leaves.cpp`）；
- `export_b0_colored_variants.py`：比较原生 RGB 导出与固定离线 SOR 变体；
- `export_live_opti_map.py`：从 live_opti raw bag 导出最终光学/声学点云。

用法：在容器内以仓库根为工作目录运行 `python3 tools/export/<tool>.py --help`；脚本自行把 `src/`、`stage3/` 加入 `sys.path`，不依赖当前目录。旧路径 `stage3/export_*.py` 已迁出（2026-12-25）。
