# tools/score

离线评分/审计脚本：只读封存的 rosbag、JSON 或导出文件，计算精度/覆盖/耗时/连续性等指标，不参与在线控制、不发布 ROS 话题。

- `score_b0_clouds.py`、`score_b0_rtab_exports.py`、`score_b0_visual_loop.py`、`score_surface_reconstruction.py`：点云/导出图/RTAB 轨迹/表面重建评分；
- `score_clear_water_runs.py`：清水盲设/往返运行汇总评分；
- `score_live_fls.py`、`score_fls_rates.py`、`score_imu_rates.py`、`score_control_prediction.py`、`score_tracking_continuity.py`：在线日志/频率/采样/控制预测/跟踪连续性评分；
- `score_rtab_update_rate.py`、`score_t2_causal_xy_ros.py`、`score_t2_sector_capture.py`：RTAB 更新率、T2 回放与扇区捕获评分。

用法：在容器内以仓库根为工作目录运行 `python3 tools/score/<script>.py --help`；脚本顶部自行把 `stage3`、`stage4`、`src`、`experiments/{audits,probes}`、`tools/{score,plot}` 加入 `sys.path`，旧路径 `stage3/score_*.py` 已迁出（2026-12-25）。
