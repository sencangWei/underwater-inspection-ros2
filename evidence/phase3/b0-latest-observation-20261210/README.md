# B0 原生地图新观测补入与远端证书对账

2026-12-10。RTAB-Map ROS Humble 实际版本 `0.23.13`。该版本的 CoreWrapper 会把被图优化器略过的本次观测暂存为节点 0，并用输入传感器戳发布地图。MapsManager 默认把 0 从占据图装配列表剔除，`map_always_update` 为 `true` 时保留它。新选项只开启这个布尔值，不动建图关键帧门、2 Hz 检测上限、三维射线、证书或位姿时间门。没有调用会用 `now()` 重发旧图的服务。 [同版本 CoreWrapper](https://github.com/introlab/rtabmap_ros/blob/0.23.13/rtabmap_slam/src/CoreWrapper.cpp#L2326-L2375) · [同版本 MapsManager](https://github.com/introlab/rtabmap_ros/blob/0.23.13/rtabmap_util/src/MapsManager.cpp#L432-L465)

## 同包回放

本地 B0 #18 密封立体相机及 SVIn2 数据，一次基线加一次候选，均按录包 1× 回放，只重建地图，无真值、飞控或路径授权。两边的 SHA-256 完全一致。候选为 `linear-half-2hz-latest`，线上开关名为 `--pipe-bay-latest-observation`。

| 指标 | 原 `linear-half-2hz` | 保留最新观测 |
| --- | ---: | ---: |
| 原生 ColorOcTree 消息 | 59 | 97 |
| 对得上估计的原始源戳 | 59/59 | 97/97 |
| 任务后（含尾段）最大地图间隔 | 9.19 s | 1.30 s |
| 中位地图间隔 | 0.59 s | 0.51 s |
| 任务末尾 5.26 秒不同地图载荷 | 9 | 10 |

两套地图在进入尾段前 8 秒及尾段内共有 19 个相同源戳，固定两端是否通过和固定路径是否存在均逐帧一致。旧采集航线的实际估计起点仍全部 STOP，不把地图变新等同于在线闭环通过。 [回放逐帧](replay-audit.json) · [基线参数](linear-half-2hz/config_snapshot/rtabmap.yaml) · [候选参数](linear-half-2hz-latest/config_snapshot/rtabmap.yaml)

原生回放输出为本机 `/tmp/b0-latest-observation-replay.qJnHEK/`，含独立录包、数据库、进程日志、快照、源码版本及复核工具输出。原始输入为 `evidence/phase3/B0_svin2_cross_pipe_survey_18/raw`。可用 `stage3/audit_latest_bay_maps.py <baseline> <candidate>` 重算。 [软件包版本](rtabmap-versions.tsv)

## #83 远端不是未知空洞

#83 的真实原生图及同源 TF 表明，终点截至 +67.39 秒仍通过，+70.49 到 +104.69 秒所取 10 张地图内，终点净空范围内均出现 1–6 个占据体素，无未知或地图外体素。所取旧航线 #85 终点仍为空闲。保留所有占据数据供评测，不能把这部分简单归为没有扫到，也不能假设它是假障碍后放行。 [逐体素净空证据](endpoint-voxels.json)

只作仿真评测，将 #83 的原生图用同源稳定 TF 变回估计局部 NED，再用同一时刻的估计艇位与仿真艇位之差对齐 Stonefish 世界。最近的评测艇位时间差不超过 12 ms。阻挡的 23 个体素观测都不落在模型实体上，中心离最近实体主柱表面 **0.43–0.70 m**，远大于 0.10 m 体素的半对角线。不同快照重复出现的团块仅含 1–10 个 26 邻接占据体素，第一张阻挡图只有 1 个。表明这批体素是局部假占据，而不是管道或主柱真的侵入净空。这个对照未写回地图，不区分错误来自双目深度、局部图配准还是融合。 [相对原场景实体逐体素对账](83-static-geometry-check.json)

一个有依据的前端对照是 RTAB-Map LocalGridMaker 的局部半径过滤。它在局部点云分割后、构建全局占据图前按邻域支持筛选，不是在全局图抹占据体素。不能因为是小团块就直接忽略碰撞，合法的细小结构也会有少量观测，需确认占据结构及净空证书没有回退。 [RTAB-Map 参数参考](https://introlab.github.io/rtabmap/api/latest/parameters.html) · [LocalGridMaker 实现](https://introlab.github.io/rtabmap/api/latest/LocalMapMaker_8hpp_source.html)

## 半径滤波不进入闭环

对同一个 #18 录包按原速新增一个只读候选。沿用最新观测方案，仅设置 0.20 m 半径（两个占据体素边长）、至少 4 个局部点。参数被原生节点加载，两边共享 25 张同源估计戳的尾段地图。两端是否通过及固定路径判定完全一致，实际艇位均未获起点证书。原生图消息 97 / 102，故不把此次地图发布间隔的变化全归因于滤波，观察相同源戳上的几何指标更有意义。

| 同戳 25 张地图的中位数 | 最新观测，不滤 | 最新观测，半径滤波 |
| --- | ---: | ---: |
| 单体素占据团块 | 4 | 5 |
| 1–4 体素占据团块 | 12 | 11 |
| 主柱邻域离面占据体素 | 1,499 | 1,546 |
| 主柱有占据支持的参考面片 | 215 | 231 |
| 管道有占据支持的参考面片 | 324 | 350 |

几何参考取原仿真场景，沿用 0.15 m 面片支持带，参考面片不等同于相机可见面片。小团块仅略少，孤立体素和主柱离面点反增。没有证明这项滤波能去掉 #83 的假占据，也没有证明真实薄结构在其他视角不会受损，不把候选写进运行配置。另没有用真值清图或降低保护。 [同戳净空对照](radius-audit.json) · [几何对照](radius-geometry.json) · [参数快照](linear-half-2hz-latest-radius-diagnostic/config_snapshot/rtabmap.yaml)

下一步从 #83 的 RTAB-Map 数据库中定位首次坏图之前各节点的局部深度和占据射线，在原有标定、已验证的源时戳和同一估计轨迹下复算。若假占据在单帧投影就存在，先对照左右视差互校和邻帧投影残差。若只在合并后出现，先核对局部图位姿变换与节点对齐。同一 #83 的门口原始双目保全后，才有条件验证这两类修法中的一项，不用另一个航线的 #18 代替。

## #82 实际绕管推进与路径回头

4090D 原生 720p、0.60×、估计反馈。交接后 30 仿真秒内，提交了 1,298 条非零水平控制命令，实际测到的合成水平推力峰值 4.67 N，但独立评测艇位水平净位移只有 0.010 m，任务超时。多份地图已经在许可条件内收到，跟踪却反复给出同一个入口体素中心。代码原先只要旧路在新图上仍可接入，就沿用旧路，即使从当前位姿重算有更直接的受证路线。 [#82 推进与失败核验](live82/online-audit.json) · [#82 封包摘要](live82/summary.json)

在 #82 的 52 张相同原生图、相同估计位姿上，前看目标使终点直线距离减少超过 3 cm 的次数从 6 次变成 43 次。只把 3 cm 用作衡量回头的诊断指标，未用作放行阈值，也不要求真正的绕障路线处处缩短直线距离。所有新目标仍逐边通过原 0.55 m 净空，未改地图、TF、新鲜度或未知区规则。这是同包计算对账，不是闭环轨迹。 [逐图反查](live82/replan-counterfactual.json) · [重算脚本](../../../stage3/audit_bay_replan.py)

开关 `--pipe-bay-replan-on-native-map` 只用于隔离的估计绕管验证。新证书图到达时从本时刻准入的位姿重搜，不能从旧路的入口接点接着追。同一地图仍复用结果、核对最新位姿与当前地图；没路就停。思路借鉴 Nav2 从当前位置开始跟踪有效路线并检查前视碰撞，实际使用现有三维证书。 [Nav2 前视与碰撞说明](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html)

#82 完整包位于本机 `.local/fast-blocker-runs-20261210/B0_svin2_cross_pipe_survey_82_failed` 及云端 `/root/autodl-tmp/stage4/evidence-stage3` 同名目录。原始 SQLite SHA-256 为 `2ccc5d6a7a65cc2b0710cdfbcba2345a9722fd1642d5692c0a908de20c876ab4`。两路原始双目只从录包省略，仍用于在线建图和估计。
