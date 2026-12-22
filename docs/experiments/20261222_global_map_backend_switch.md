# 20261222 全局地图后端选择开关与离线对比入口

状态：active（只加开关和离线对比入口，不改现有视觉主图默认行为）

## 背景

- 清水阶段先以现有视觉 RTAB-Map 主图作为基线；
- 后续浑水实验验证声纳主图，两种后端并行保存在仓库，等两类实验数据齐了再决定去留；
- 本轮只落最小的可切换骨架：
  1. runner 增加 `--global-map-backend visual_rtab|sonar_graph`；
  2. 增加离线对比入口 `experiments/replays/compare_global_map_backends.py`；
  3. 默认仍为 `visual_rtab`，不改变现有视觉主图的参数和开关语义。

## 后端开关

- 文件：`stage3/run_b0_live_opti_acoustic.py`
  - 新增 `--global-map-backend`，默认 `visual_rtab`；
  - `resolve_global_map_backend()`：
    - `visual_rtab`：不额外开启任何开关；`--map-fusion-echo-weight` 未显式指定时仍为 `0.5`；
    - `sonar_graph`：当前 v0 预设，自动打开
      - `--echo-pose-graph`
      - `--echo-pose-graph-feedback`
      - `--echo-pose-graph-rtab-links`
      - `--echo-pose-graph-omni-scans`（仅 `echo_omniscan3d`）
      - `--map-fusion-echo-weight` 默认变 `1.0`（显式指定时尊重显式值）；
  - 运行目录的 `live_route.json` 记录 `global_map_backend`。

说明：当前 `sonar_graph` 是“声纳优先”的可运行预设，底层仍是现有 Echo/Omni 姿态图 + 声纳回环入 RTAB + `stage3_map` 融合链路；独立纯声纳全局主图后端后续在同一开关后面替换，不改变调用方接口。

## 离线对比入口

- 文件：`experiments/replays/compare_global_map_backends.py`
- 输入：
  - `--visual-run <run_dir>`（可重复）
  - `--sonar-run <run_dir>`（可重复）
  - 或 `--manifest <json>`：`{"root": "...", "backends": {"visual_rtab": [...], "sonar_graph": [...]}}`
  - 可选 `--summary <json>`
- 每个运行目录复用现有 `score_unified_frame_ab._score_run`：
  - 读取 `/stage3/provisional/odometry`、`/stage3/live_tf`、真值 `/bluerov2/odometry`，输出 raw / mapcorr 的 xy、z、yaw RMSE/最大/末端误差；
  - 汇总 tracking_loss 恢复次数、任务时长；
  - 抽取 `echo_pose_graph_summary.json` 的关键帧/回环/RTAB 链接计数和 Omni 发布摘要；
  - 只读查询 `rtabmap.db` 的 Node 数、Link 类型计数和 `type=4` 用户闭环对数；
  - 按后端聚合多次运行的 mean/std。
- 已用现有运行 `B0_live_opti_echo_omniscan3d_plan_rtablinks_02` 冒烟验证：
  - `completed=true`，raw xy RMSE 8.46 cm，mapcorr xy RMSE 4.58 cm；
  - RTAB DB：nodes 363，user closure 126 行 = 63 对；
  - Echo summary：keyframes 485，closures 107，rtab_links_sent 76。

## 测试

- `tests/b0/test_compare_global_map_backends.py`：聚合 mean/std、CLI/manifest 运行列表合并；
- `stage3/tests/test_b0_live_opti_acoustic_runner.py`：`visual_rtab` 默认行为不变、`sonar_graph` 预设开关与显式 weight 优先；
- 相关测试全部通过。

## 证据与文件

- `stage3/run_b0_live_opti_acoustic.py`
- `experiments/replays/compare_global_map_backends.py`
- `tests/b0/test_compare_global_map_backends.py`
- 备份：`.local/backups/global-map-backend-20261222/`
