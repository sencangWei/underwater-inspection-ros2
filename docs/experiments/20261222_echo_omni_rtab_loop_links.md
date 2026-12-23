# 20261222 Echo/Omni 回环写入 RTAB-Map 用户闭环图

状态：active（第一版：Echo+Omni 声纳姿态图回环 → RTAB-Map `kUserClosure`）

## 问题与目标

- 之前 Echo 姿态图只发布 `stage3_map -> stage3_odom` 的融合修正，没有把声纳回环作为约束写入 RTAB-Map 主图；RTAB 已有点云/OctoMap/planning map 不会因声纳回环重新优化。
- 本轮目标：
  1. 把 Echo 以及 Omni port/stbd 扫描接入同一套在线关键帧姿态图；
  2. 将验证通过的声纳回环转换成 RTAB-Map 用户闭环链接，通过 RTAB `add_link` 服务真正写入主图；
  3. 保持现有 RTAB/Nav2/规划/pilot 布置与安全合同不变，作为 opt-in 开关验证。

## 实现

### 1. RTAB 回环链接核心

- 新增 `src/b0/localization/rtab_loop_link.py`（纯 NumPy，无 ROS）：
  - `nearest_node()`：按时间戳找最近的 RTAB 节点，受 `--rtab-node-time-tolerance-s`（默认 0.35 s）限制；
  - `build_rtab_loop_link()`：
    - 声纳回环测量 `T_target_body^-1 T_source_body` 转为 RTAB `Link` 的 `T_from^-1 T_to`（source 新节点 → target 旧节点）；
    - 用 RTAB 节点时间戳与声纳关键帧时间戳之间的原始 odometry 位姿差补偿时间量化误差；
    - 输出 2D 平面嵌入的 6-DoF relative transform 和 6×6 information matrix（水平平移强约束，z/roll/pitch 弱约束，默认不把 ICP 航向做强约束）；
    - `Link::kUserClosure` 类型编号 4。

### 2. Echo 姿态图节点接入 RTAB 图

- `src/b0/adapters/ros2/echo_pose_graph_node.py`：
  - 新增 `--rtab-add-link`（启用 RTAB graph link 写入）、`--rtab-info-topic`（默认 `/stage3/map/info`）、`--rtab-add-link-service`（默认 `/stage3/map/rtabmap/add_link`）、`--rtab-node-time-tolerance-s`；
  - 订阅 RTAB `rtabmap_msgs/Info`，维护 `ref_id <-> stamp` 索引；
  - 声纳回环被接受时进入 pending 队列，等 RTAB 信息流越过关键帧时间戳 + tolerance 后匹配源/目标 RTAB 节点，调用 `AddLink` 服务；
  - 记录 `rtab_nodes_seen / rtab_links_queued / sent / failed / no_node / timed_out / service_unavailable / pending / last_link` 到摘要；
  - 兼容原有 `map->odom` 修正发布与 trace 格式。
- `stage3/run_b0_live_opti_acoustic.py` 新增 `--echo-pose-graph-rtab-links`（隐含 `--echo-pose-graph`），向 Echo 节点传递 `--rtab-add-link`。

### 3. Omni port/stbd 标准声纳话题与多扫描关键帧

- 新增 `src/b0/adapters/sim_stonefish/omni_adapter.py`：
  - 为 `omniscan3d_port` / `omniscan3d_stbd` 提供 `SensorProfile`（128 beam × 256 bin、90° 垂直扇面、0.8° 沿航迹、0.5–30 m、下挂中心 `(0,0,-0.22)` FLU、±45° forward-outward、12° 下倾）；
  - 复用 Echo 的 FLS 解码与 mount 几何，生成标准 `b0.contracts.SonarScan`。
- 新增 `src/b0/adapters/sim_stonefish/omni_node.py`：
  - 订阅两路 Omni 图像，发布标准话题 `/b0/sensors/sonar/omniscan3d_port/scan`、`/b0/sensors/sonar/omniscan3d_stbd/scan`；
  - 记录 frame/valid beams/decode error/timestamp/延迟汇总。
- `echo_pose_graph_node.py`：
  - 新增可重复 `--extra-scan-topic`、`--extra-scan-sync-tolerance-s`（默认 0.08 s）、`--extra-scan-wait-s`（默认 0.08 s）；
  - 以 Echo 扫描为主时钟，短暂等待 Omni 扫描并按最近时间戳合并二维声纳点；记录每路 `received / decode_errors / timestamp_regressions / matched / missed / points`；
  - 关键帧点云由 Echo+Omni 合并，回环 ICP/位姿图和 RTAB 链接因此同时使用 Echo/Omni 观测。
- `run_b0_live_opti_acoustic.py` 新增 `--echo-pose-graph-omni-scans`（隐含 `--echo-pose-graph`，要求 `echo_omniscan3d`），自动启动 `omni_scan_publisher` 并给 Echo 节点传两路 extra topic。

## 离线回放验证（`plan_wide_02/raw`）

- Echo-only：2,318 samples，454 keyframes，126 loops；raw xy RMSE 7.862 cm → optimized 4.396 cm，max 15.106 → 9.658 cm，end 15.106 → 6.241 cm。
- Echo+Omni：2,318 samples，464 keyframes，137 loops；raw xy RMSE 7.889 cm → optimized 4.420 cm，max 15.054 → 9.251 cm，end 15.054 → 6.759 cm。
- 结论：加入 Omni 投影点后回环数略增（126→137），位置精度基本相当，未见明显退化。

## 在线宽域实跑验证

- 运行：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_rtablinks_02`（domain 232，原速 1×，`--wide-survey --echo-pose-graph-feedback --echo-pose-graph-rtab-links --echo-pose-graph-omni-scans --rtabmap-memory-thr 0 --rtabmap-time-thr 0`）。
- 结果：
  - `completed=true`，tracking_loss **74/74 恢复**，所有进程正常退出（`svin2=-9` 为收尾终止）；
  - Echo producer 2,440 帧；Echo 姿态图关键帧 **485**、回环 **107**、优化 **107**、修正发布 484；
  - Omni port/stbd 各发布 **2,453** 帧，decode errors 0；Echo 节点合并匹配 port **2,422** / stbd **2,419** 次，贡献约 6.8万 / 5.9万点；
  - RTAB 索引节点 363；回环链接队列 107，`rtab_links_sent=76`、`rtab_links_no_node=31`、`timeout=0`、服务不可用=0；
  - RTAB 数据库 `Link` 表新增 **type=4（kUserClosure）126 行 = 63 对双向用户闭环链接**（RTAB 对同一条链接存双向记录）；日志中另有少量链接因涉及的 RTAB 节点不在 Working Memory 被 addLink 拒绝（约13条请求），未影响运行完成；
  - 之前 `rtablinks_01` 因服务名写成 `/stage3/map/add_link`（实际为 `/stage3/map/rtabmap/add_link`）导致 0 条写入，本轮已修正。
- 单元测试：
  - `tests/b0/test_rtab_loop_link.py`：节点时间匹配、时间戳补偿、RTAB 链接方向/信息矩阵；
  - `tests/b0/test_omni_adapter.py`：Omni profile 与标准解码；
  - `tests/b0/test_echo_pose_graph_node.py`：RTAB Info/AddLink 服务调用与额外 Omni 扫描合并；
  - `tests/b0` 共 **32 passed**；stage3 runner/nav 相关 **14 passed**。

## 短路线 RTAB 用户闭环入图率提升（20261223）

- 现象：清水声纳主图短路线盲设（`blind_goal_sonar_04/05/06`）中，Echo 选中闭环 133～173 条，但 `rtab_links_not_in_wm` 高达 114～170，实际 `rtab_links_sent` 只有 1～11；RTAB 数据库中 `Node.weight=-9` 的节点达 148/258。
- 根因：短路线到点后悬停约 100 s，`RGBD/LinearUpdate=0.05` 下悬停期间生成的 RTAB 节点不在 Working Memory（`weight=-9`），而 Echo 选中的闭环大多发生在悬停自环，时间映射落到这些非 WM 节点，被 `add_link` 前置过滤。
- 修复：
  - `run_b0_live_opti_acoustic.py` 新增 `--rtabmap-linear-update` 覆盖 `RGBD/LinearUpdate`；
  - `sonar_graph` 后端预设默认 `RGBD/LinearUpdate=0.001 m`（显式参数可覆盖，`visual_rtab` 保持原 profile 0.05 m 不变）；
  - 测试更新 `test_global_map_backend_presets_leave_visual_default_unchanged`，22 passed。
- 验证（清水 `sonar_graph` 盲设 `(7.0, 0.2)`，原速 1×）：
  - `sonar_08`（显式 0.001）：completed，WM 237/247，queued 169，sent 122，not_in_wm 17，DB Link(type=4)=238 行（119 对双向）；
  - 预设默认开启后：
    - `sonar_10_failed`：入图 sent 21/22，但因 Nav2 中途 `empty_path` 未到点（`blind_goal_not_reached`），与入图修复无关；
    - `sonar_11`：completed，WM 227/231，sent 128/175，not_in_wm 20，type4=254 行；
    - `sonar_12`：completed，WM 237/243，sent 107/169，not_in_wm 36，type4=198 行；
    - `sonar_13`：completed，WM 242/243，sent 93/126，not_in_wm 9，type4=164 行；
    - `sonar_09`：completed，WM 255/257，但该次 Echo 低点数扫描多，未产生候选闭环（selected_closures=0）。
  - 对比修复前 sent/queued 约 0.6%～6.2%，典型运行提升到 **63%～74%**（`sent/queued`），实际写入 RTAB 的 type=4 双向记录从 18 行提升到 164～254 行；任务成功轮均到点锁存并保持。
- 局限：悬停自环仍受 Echo 扫描质量影响；`sonar_10_failed` 的 `empty_path` 属于导航重规划失败，不在本项入图修复范围。

## 局限与下一步

- 仍有一批回环因 RTAB 节点时间容差/Working Memory 失败而未入图；后续可增加 WM 状态判断/重试、调整容差或保持所有节点在工作内存。
- 本轮验证了用户闭环链接真实写入 RTAB 数据库，但尚未做“有/无 acoustic user link”的多组配对精度 A/B，也尚未用写入后的 RTAB 图重建/重融 OctoMap 和 planning volume。
- SVIn2/OKVIS 的 Ceres 主图尚未直接加入声纳回环因子；当前进入的是 RTAB-Map 主图。
- 规划体仍是此前从 RTAB/声纳离线融合结果；后续可在启用 acoustic user link 的跑次上重新导出地图和 planning volume 验证精度收益。
- 安全合同未改：Echo/Omni 新节点只读仿真图像并发布标准 SonarScan；RTAB add_link 为 opt-in。

## 复现

```bash
# 单元测试
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 rov-b0:175 \
  bash .local/stage4_paper_run.sh python3 -m pytest -q tests/b0

# 在线宽域验证（Echo+Omni 回环写入 RTAB 图）
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_plan_rtablinks_02 232 \
  --wide-survey --echo-pose-graph-feedback --echo-pose-graph-rtab-links \
  --echo-pose-graph-omni-scans --rtabmap-memory-thr 0 --rtabmap-time-thr 0
```

## 证据路径

- 运行目录：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_rtablinks_02/`
- Echo 姿态图摘要：`evidence/phase3/B0_live_opti_echo_omniscan3d_plan_rtablinks_02/echo_pose_graph_summary.json`
- Omni 发布摘要：`.../omni_scan_publisher_summary.json`
- RTAB 数据库：`.../rtabmap.db`（`Link.type=4`）
- 代码：`src/b0/localization/rtab_loop_link.py`、`src/b0/adapters/ros2/echo_pose_graph_node.py`、`src/b0/adapters/sim_stonefish/omni_adapter.py`、`src/b0/adapters/sim_stonefish/omni_node.py`、`stage3/run_b0_live_opti_acoustic.py`
