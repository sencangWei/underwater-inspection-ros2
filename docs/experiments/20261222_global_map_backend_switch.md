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

## 20261222 清水首轮两组实跑

路线：`--wide-survey`，原速 1x，`--rtabmap-memory-thr 0 --rtabmap-time-thr 0`；两组均 `completed=true`。

| 指标 | visual_rtab（视觉主图） | sonar_graph（声纳优先预设） |
|---|---:|---:|
| 运行目录 | `B0_live_opti_echo_omniscan3d_clear_visual_rtab_01` | `B0_live_opti_echo_omniscan3d_clear_sonar_graph_01` |
| tracking_loss / 恢复 | 65 / 65 | 50 / 50 |
| 任务时长 s | 234.58 | 230.69 |
| raw xy RMSE / max / end (m) | 0.0257 / 0.0607 / 0.0245 | 0.0813 / 0.1552 / 0.1551 |
| mapcorr xy RMSE / max / end (m) | 0.0305 / 0.0893 / 0.0213 | 0.0496 / 0.1065 / 0.0579 |
| mapcorr z RMSE / end (m) | 0.0179 / 0.0212 | 0.0117 / 0.0180 |
| mapcorr yaw RMSE / end (deg) | 0.194 / 0.161 | 0.232 / 0.018 |
| RTAB 节点 | 424 | 367 |
| RTAB user closure 对 | 0 | 66（Link type=4 共132行） |
| Echo/Omni | 未启用 | 关键帧474、回环108、链接发送87；Omni port/stbd 2390/2391 帧 |

结论（单轮，清水）：
- 清水下视觉主图 xy 轨迹明显更好；声纳优先预设的 xy 误差约 4.96 cm，但仍能完成整轮，tracking_loss 更少，yaw 末端更小，回环已真实写入 RTAB 图。
- 本轮对照包含预设差异（声纳预设启用 Echo/Omni 回环、`map->odom` 反馈和 `echo_weight=1.0`）；后续浑水实验继续用同一开关对比。
- 离线汇总：`evidence/phase3/B0_clear_visual_vs_sonar_compare_01.json`。

## 20261222 浑水（参考档 Jerlov 0.20、无流）两组实跑

新增 `--water-jerlov` 仅覆盖快照 `world.scn` 的 `<water jerlov>` 和 `condition.yaml` 的 `jerlov`，保留原来无流、路线、相机和声纳布局；清水档默认仍为 0.10。两组条件快照均记录 `jerlov: 0.2`、`current.ned_mps: [0,0,0]`，`completed=true`。

| 指标 | visual_rtab（浑水视觉主图） | sonar_graph（浑水声纳优先预设） |
|---|---:|---:|
| 运行目录 | `B0_live_opti_echo_omniscan3d_turbid_visual_rtab_01` | `B0_live_opti_echo_omniscan3d_turbid_sonar_graph_01` |
| tracking_loss / 恢复 | 59 / 59 | 69 / 69 |
| 任务时长 s | 232.11 | 234.59 |
| raw xy RMSE / max / end (m) | 0.1405 / 0.3059 / 0.3048 | 0.1650 / 0.2934 / 0.2429 |
| mapcorr xy RMSE / max / end (m) | 0.1074 / 0.3088 / 0.2468 | 0.1163 / 0.1969 / 0.1605 |
| mapcorr z RMSE / end (m) | 0.0119 / 0.0200 | 0.0481 / 0.0933 |
| mapcorr yaw RMSE / end (deg) | 0.288 / 0.444 | 0.850 / 1.310 |
| RTAB 节点 | 411 | 368 |
| RTAB user closure 对 | 0 | 21（Link type=4 共42行） |
| Echo/Omni | 未启用 | 关键帧482、回环37、链接发送26；Omni port/stbd 2445/2447 帧，匹配2407/2403 |

对比小结（单轮）：
- 相对清水，两组 xy 误差都明显变大：`visual_rtab` mapcorr xy RMSE 3.05→10.74 cm，max 8.93→30.88 cm，end 2.13→24.68 cm；`sonar_graph` 4.96→11.63 cm，max 10.65→19.69 cm，end 5.79→16.05 cm。
- 这档浑水下 `sonar_graph` 的 xy max/end 漂移更小（19.69/16.05 cm vs 30.88/24.68 cm），但 xy RMSE、z 和 yaw 误差暂不占优，回环数也从 108 降到 37（user closure 66→21 对）；说明 v0 声纳优先预设还需改进声纳主图/滤波与回环稳定性，不能据此宣称声纳后端已胜出。
- 离线汇总：`evidence/phase3/B0_turbid_visual_vs_sonar_compare_01.json`。

## 20261222 声纳后端浑水改进（回环门限/航向）

### 离线定位问题

- 对 `turbid_sonar_graph_01/raw` 做离线回放：默认 `loop_max_translation_correction_m=0.12` 在浑水漂移下只接受 36 个回环；放宽到 0.30 m 并打开 `use_loop_yaw` 后：
  - 回环 36 → 132，xy RMSE 11.88 → 7.81 cm，end 15.95 → 11.65 cm，yaw RMSE 0.813 → 0.351°；
  - 清水回放中该配置回环 112 → 143，xy RMSE 4.16 → 4.55 cm、yaw 0.23 → 0.505°，略有代价但可接受（清水仍以视觉主图为准）。
- 实现在 `echo_pose_graph_node.py` 增加 `--use-loop-yaw`、`--loop-max-translation-correction-m`、`--loop-max-rotation-correction-rad`；
- `sonar_graph` 预设固定使用 `use_loop_yaw=true`、回环平移门限 0.30 m、回环航向门限 0.15 rad；`visual_rtab` 不传这些覆盖，保持原默认。

### 在线验证

清水第二组（与视觉清水组同配置，`--water-jerlov 0.10`）：
- `sonar_graph`：关键帧483、回环157、链接发送97、RTAB user closure 68 对；mapcorr xy RMSE/max/end = 5.90/13.77/4.38 cm，yaw RMSE/end = 0.483/0.200°；仍慢于清水视觉主图（3.05/8.93/2.13 cm、yaw 0.194°），符合预期。

浑水组（Jerlov 0.20，无流）：
- 第三组 `turbid_sonar_graph_03`：`completed=true`，tracking_loss **45/45 恢复**；关键帧472、回环 **156**、链接发送116、RTAB user closure **93 对**；mapcorr xy RMSE/max/end = **4.44/10.70/0.49 cm**，yaw RMSE/end = 0.687/0.436°，z RMSE = 1.42 cm。
  - 对比同浑水视觉主图（`turbid_visual_rtab_01`）mapcorr xy 10.74/30.88/24.68 cm，声纳主图 xy 明显更好，yaw 端与视觉相当（0.436° vs 0.444°），说明改进后的声纳后端在浑水已真正起作用。
- 第二组 `turbid_sonar_graph_02` 是坏轮次：视觉原始里程计自身最大/末端漂到 75/74 cm，离线用声纳回环最多也只能压到 16.4/58.6 cm；在线 mapcorr 为17.54/70.3/69.67 cm、yaw 0.233/0.047°。该轮说明没有回访的末段纯漂移仍不能被 2D 声纳回环修正，需要后续更强的声纳里程计/多模态约束，不能只靠回环。
- 本轮只调整了 `sonar_graph` 预设，不改安全合同和清水视觉主图默认。

证据：
- `evidence/phase3/B0_clear_visual_vs_sonar_compare_02.json`
- `evidence/phase3/B0_turbid_visual_vs_sonar_compare_03.json`
- 运行目录：`...clear_sonar_graph_02`、`...turbid_sonar_graph_02`、`...turbid_sonar_graph_03`
- 备份：`.local/backups/sonar-backend-tune-20261222/`

## 20261222 声纳尾段兜底与 RTAB 用户闭环入图成功率

实现：
- `unified_map_tf_node.py` 新增 `--max-echo-update-age-s`：Echo 修正位姿超过该时间没有变化时，统一 TF 临时退回 RTAB-only；收到新的声纳回环修正后自动恢复使用 Echo。`sonar_graph` 预设设为 10 s，`visual_rtab` 默认关闭（不改变原行为）。
- `rtab_loop_link.py` 的 `nearest_node` 支持 `allowed_ids`，优先匹配仍在 RTAB Working Memory 的节点，最近节点不在 WM 时回退到容差内最近的 WM 节点。
- `echo_pose_graph_node.py`：
  - 订阅 `Info.wm_state` 维护 WM 节点集合；
  - 记录 `rtab_wm_nodes_last / rtab_links_not_in_wm / rtab_links_duplicates / rtab_link_pairs_sent`；
  - 同一 `(from,to)` 节点对只调用一次 `add_link`；
  - `sonar_graph` 预设把 RTAB 节点时间匹配容差从 0.35 s 提到 0.60 s。

在线验证：
- 浑水第4组 `turbid_sonar_graph_04`：`no_node=0`，发送86条、RTAB 写入80对（93%）；10 s 尾段兜底实际触发181次（`stale_echo_update_publishes`）。该轮原始视觉里程计自身漂到0.83 m，RTAB 也漂，兜底无法凭空修复；mapcorr xy20.17/81.64 cm，yaw0.262/0.052°，但链路行为验证通过。
- 浑水第5组 `turbid_sonar_graph_05`：`completed=true`，tracking_loss 15/15 恢复；关键帧458、回环144、队列144、发送97、`no_node=0`、`not_in_wm=27`、`duplicates=15`、RTAB user closure **89 对**（发送成功率92%；此前 `clear_sonar_graph_02` 为68/97=70%，`turbid_sonar_graph_03` 为93/116=80%）；mapcorr xy RMSE/max/end = **5.08/15.85/15.83 cm**，yaw 0.475/0.073°，z 2.71/6.33 cm。对比浑水视觉主图 xy 10.74/30.88/24.68 cm，xy 仍明显更好；本轮声纳更新持续到末段，兜底未触发（0 次）。
- 测试：`tests/b0` 35 passed，stage3 runner 相关通过；新增 unified TF 更新超时退回测试与 WM 节点回退单测。

证据：
- `evidence/phase3/B0_turbid_visual_vs_sonar_compare_04.json`
- `evidence/phase3/B0_turbid_visual_vs_sonar_compare_05.json`
- 运行目录：`...turbid_sonar_graph_04`、`...turbid_sonar_graph_05`
- 备份：`.local/backups/tail-fallback-rtab-links-20261222/`

