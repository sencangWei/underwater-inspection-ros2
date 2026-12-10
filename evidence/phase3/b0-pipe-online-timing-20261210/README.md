# B0 在线绕管接管与时序 · 2026-12-10

同一 4090D 云机，B0 无流、原生 720p、0.60 倍墙钟、SVIn2 反馈。真值仅用于原包封存后的评分。继续使用 250 ms 位姿时效、1500 ms 地图时效、120 ms 引导有效期、0.55 m 净空和未知区禁止通行。每臂一次，不构成精度验收。录包关闭原始两目彩色图像存储但不改变实际采集、估计和建图。

## 修复与对照

- **转换耗时。** #89 已在线计算一条五点路线，但任务返回晚于接管地图约 12 秒源时间。它耗时 20.35 秒墙钟，结果回来时地图已被更新替代并过期，始终没有引导。将三个 #91 原始 ColorOcTree 载荷离线用旧／新解析逐格比较，整幅体素、原点、分辨率完全相同，解码墙钟由 1333–1359 ms 下降到 141–147 ms。 [同源快照的逐次数据](exact-octree-decode-ab.json)
- **独立的入口限推串用。** #88 的日志显示估计路线已产生推进，但接管后仍出现 16 次入口制动日志。入口制动和跟踪共用 PID，前者还在按原测绘终点限推，接近该点时会把可用向前推力压到零。修复只在 `task_finished` 前执行入口制动，不改变跟踪自己的 7 N 上限、地图/位姿准入及碰撞逻辑。
- **不是缓存的地图冒充新数据。** #89 的封存包中，交接后 30 秒只有一份新地图。#87 以实验选项将 `RGBD/LinearUpdate` 从 0.05 m、`RGBD/AngularUpdate` 从原生默认 0.1 rad 分别设为 0，保留 2 Hz 检测上限。来源为对应的 [RTAB-Map 参数定义](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h)。不靠增加地图年龄或修改源戳使证书通过。

## 试次索引

- #89，未改解析对照。`#90` 第一次启动参数把 CPU 编号写成短横范围，被解析器拒绝，未启动模拟或录包。使用逗号分隔列表后以新编号 #89 完整运行。 [接管 trace](B0_svin2_cross_pipe_survey_89_failed/live_3d_actual_start.jsonl) · [失败摘要](B0_svin2_cross_pipe_survey_89_failed/summary.json)
- #88，只加速地图解析。可用地图的五次计算在约 0.54–0.64 秒墙钟返回，触发 225 条带可用引导时间邻近证据的非零水平推进指令，未到终点。后续间歇 STOP，仍记录为失败档。 [接管 trace](B0_svin2_cross_pipe_survey_88_failed/live_3d_actual_start.jsonl) · [控制记录](B0_svin2_cross_pipe_survey_88_failed/pilot.jsonl) · [封存包核验](88-verified-actuation.json)
- #87，加速解析，分离入口制动，并开启静止更新。接管之后不再出现入口制动；地图恢复接近 2 Hz 更新。57 次任务在 0.48–0.67 秒返回，末段仅三次从当时位姿得到了可行路，三次返回时地图到里程计的转换都已改变，所以没有授权运动。保留为复现试验，不采用为默认。 [接管 trace](B0_svin2_cross_pipe_survey_87_failed/live_3d_actual_start.jsonl) · [固定点同时对照](B0_svin2_cross_pipe_survey_87_failed/live_3d_queries.jsonl) · [配置快照](B0_svin2_cross_pipe_survey_87_failed/config_snapshot/rtabmap.yaml)

后续跟踪器的临时文件改用原生二进制列，保留 ColorOcTree 的原始字节往返校验以及同一套三态体素校验，不改变常规 CSV 导出。三个旧原包快照批量 CSV 的解码墙钟约 141–144 ms，改用二进制约 22–26 ms，三张图和前两种解码的内容哈希相同。 [原生二进制同包对照](exact-native-binary-ab.json)

- #86，快速二进制解析和入口／跟踪限推解耦，保持旧地图采样策略。原生地图计算已进入在线推进，录到 126 条引导和 215 条非零水平推进，仍因 30 秒预算到期失败。对第一次放行路线用原包回算，路线约 2.94 m，最大局部深度约 3.85 m，但 16 个控制采样的目标全停在第一个 10 cm 体素中心。该体素中心是 A* 起点接头，不是绕行目标。 [封存包核验](86-verified-actuation.json) · [原地图与七点路线](sealed-map-cadence-and-path.json) · [接管 trace](B0_svin2_cross_pipe_survey_86_failed/live_3d_actual_start.jsonl)
- #85，允许在直接边仍受证时跳过起点体素中心。计算用时 0.13–0.22 秒墙钟，其中二进制解码 80–107 ms。录到 43 条引导、74 条非零水平推进，仍未通过管道。在 #86 的同源事后反查中，起点及 16 个采样时刻的直连下一个路点均不满足证书，不能强行跨过去。接下来需要补足入口处、入口体素到第一段下降路线之间的实测覆盖，并在接近时维持新观测更新，而不是降低净空或增加地图时效。 [封存包核验](85-verified-actuation.json) · [同源直连反查](86-connector-recheck.json) · [接管 trace](B0_svin2_cross_pipe_survey_85_failed/live_3d_actual_start.jsonl)

原包、完整进程日志和配置快照保留在云机 `/root/autodl-tmp/stage4/evidence-stage3/`，分试次隔离。此目录只同步紧凑核验产物，不替代原包。场景 XML、相机采样和标定没有重新设定。
