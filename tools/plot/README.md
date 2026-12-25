# tools/plot

离线画图脚本：把审计/评分结果画成图，不参与在线控制。

- `plot_b1_map_quality_audit.py`：同 epoch 占用与实测立柱深度图；
- `plot_bay_approach_brake.py`：离线制动证据（原位置/速度尺度）；
- `plot_rtab_update_rate.py`：处理帧数、小运动决策与新增栅格内容；
- `plot_t2_velocity_mode.py`：机体速度可观测性与侧柱扫描时序。

用法：在容器内以仓库根为工作目录运行 `python3 tools/plot/<script>.py --help`；脚本顶部自行设置 `sys.path`（`stage3`、`stage4`、`src`、`experiments/{audits,probes}`、`tools/{score,plot}`）。旧路径 `stage3/plot_*.py` 已迁出（2026-12-25）。
