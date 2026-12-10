# 在线建图路线 · 当前估计点起步验证

原功能湾的三维只读查询从固定端点开始。本探针保留这一默认模式，并增加独立的实际起点诊断。从 Stage 2 路由的完整 SVIn2 位姿取实时起点，必须同戳匹配最新准入状态，与原生图处在同一时钟历元，且地图与局部里程计的转换从地图采样到当前位姿没有变化。它复用原生 OctoMap、原有三态体素转换和 0.55 m 净空证书。没有可靠起点或路线就不放行，不把未知当空闲。

实际起步候选在查询投递时核对时效。探针没有执行授权、跟踪器或推进发布，输出不能直接驱动艇。开始跟踪之前还需用当时最新地图和位姿重新复核，以及运行中检查地图、位姿时间和 STOP。路由的 250 ms 位姿阈值不变，下面的 1500 ms 仅为约 1 Hz 地图的明确诊断参数，不是正式部署阈值。

## 同包原速对照

从仓库根目录执行，修改为对应机器上的环境激活方式和录包目录。下面只播放仿真时钟、占据地图、私有 TF 和估计状态，**不重播真值或推进输入**。以已有录包评估规划，并非重新运行仿真或 SVIn2。

```bash
source scripts/env.sh  # 云容器使用已部署的 activate-720p.sh
p="$PWD/.local/stage3-humble/root/opt/ros/humble"
export PYTHONPATH="$p/local/lib/python3.10/dist-packages:$p/lib/python3.10/site-packages:$PWD/stage3:$PYTHONPATH"
export LD_LIBRARY_PATH="$p/lib:$p/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export AMENT_PREFIX_PATH="$p:$AMENT_PREFIX_PATH"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=199 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
run="$PWD/evidence/phase3/B0_svin2_cross_pipe_survey_18"
out=$(mktemp -d /tmp/stage3-live-start-replay.XXXXXX)

python3 stage3/probe_live_bay_3d.py --pilot "$run/pilot.jsonl" \
  --output "$out/fixed.jsonl" --task-seconds 44 \
  --ros-args -p use_sim_time:=true >"$out/fixed.log" 2>&1 &
fixed_pid=$!
python3 stage3/probe_live_bay_3d.py --pilot "$run/pilot.jsonl" \
  --output "$out/live.jsonl" --task-seconds 44 --start-from-admitted-pose \
  --live-map-max-age-ms 1500 --ros-args -p use_sim_time:=true \
  -r __node:=stage3_live_bay_3d_actual_start >"$out/live.log" 2>&1 &
live_pid=$!
trap 'kill -INT "$fixed_pid" "$live_pid" 2>/dev/null || true' EXIT
sleep 3
ros2 bag play "$run/raw" --rate 1.0 --disable-keyboard-controls --topics \
  /clock /stage3/map/octomap_full /stage3/live_tf /stage2/feedback/status \
  /stage2/feedback/odometry /stage3/provisional/odometry >"$out/player.log" 2>&1
kill -INT "$fixed_pid" "$live_pid" 2>/dev/null || true
wait "$fixed_pid"
wait "$live_pid"
printf '%s\n' "$out"
```

B0 #18 本机原速回放，固定点 5 条规划路线、1 次 STOP。实际起点 5 次均因起点净空未被认证而 STOP，另有 2 次快照因地图至里程计坐标转换变化而在查询前拒绝。按原包源时间戳和地图哈希复核，5 个实际起点 3 个在原生图范围外、2 个在未知体素，距离最近认证体素中心为 1.116–1.213 m，而对应终点全部已认证。需要补齐从艇当前位置向前的测量覆盖，不能直接把固定起点的正例接到实际推进，也不应通过放宽未知或净空规则把覆盖缺口算成能走。

在线功能湾可用 `--pipe-bay-live-actual-start-max-age-ms 1500` 同时启用实际艇位探针，两个结果文件分开记录。配合 `--pipe-bay-observed-start` 可在原采集航迹后增加脚本接近作对照，仍不发送规划驱动指令。云端 #99 以真实估计艇位拿到一次 2.502 m 的净空认证三维路线，但随后走廊保护停止。减慢接近的 #96 仍触发保护，不切换默认航线。 [在线试次与对账](../evidence/phase3/b0-actual-start-approach-20261210/README.md)

在 #96 的同一航线上，增加可选 `--pipe-bay-approach-brake` 给入口纵向提前限推。云端 #95/#94 两次跑完监测尾段，均未前冲越过目标，实际估计艇位共得到三条合格三维路线，仍无规划驱动推进、未精确停在目标。两次 720p 执行都是 0.60 倍墙钟的独立诊断。 [两次复跑与定速对照](../evidence/phase3/b0-bay-brake-20261210/README.md)

## 实验性闭环接管

仅隔离的 0.60× Stonefish 演示可在上述入口命令加 `--pipe-bay-track`。加速或减速只影响墙钟，原 250 ms 估计时效、0.55 m 净空和未知区判据不变。完成脚本测绘后，实际起点探针才可发 `/stage4/live_bay/guidance`。每个目标最多前看 0.16 m，证书绑定最近原生地图内容与源戳、精确 SVIn2 位姿及当前地图对局部坐标变换。探针不会发布推力。原测绘 pilot 是唯一推力发布者，入口脚本退出后才检查并使用受证目标。

证书只在 120 ms 内有效。Map/TF/位姿不匹配、未知或受阻路线时，水平推力和偏航力矩归零。Bar30 有效时仅保持交接或中断瞬间的实测深度，不移往路径里的深度。Bar30 或时钟失效，或有碰撞回报时立即全部归零并退出。不会退回冻结地图、真值或脚本航线。`--pipe-bay-track-seconds 30` 设置交接后的源钟预算，最多 30 秒，超时记不通过。`live_bay_tracking_started` 只代表接收了一个有效证书，`live_bay_tracking_sample` 记录当时实际估计艇位和受证目标，`live_bay_goal_reached` 才代表完成目标保持判定。仅看到规划路线、非零推力或程序收尾不算绕管通过。

接管期间只使用三维路线跟踪的独立限推，不再叠加原入口的纵向制动。旧入口目标并非规划终点。OctoMap 的批量解析保持原始体素、未知区和碰撞判据一致。可用 `--pipe-bay-refresh-stationary-map` 独立试验，让 RTAB-Map 以原 2 Hz 上限处理艇近乎静止时的新观测。两项运动门设为零仅适用于这个选项，下游不对缓存重打时间戳。逐次记录见 [在线接管时序对照](../evidence/phase3/b0-pipe-online-timing-20261210/README.md)。

`--pipe-bay-entry-coverage` 是独立的 93 秒补扫试验，需要已有的向下双目安装和入口制动。它在管道上游增加两个不同位置的观测站，回到同一个交接目标。它没有改变净空、限推、实际估计起步和碰撞核验。 [最新分段与补扫试次](../evidence/phase4/segmented-demo-20261210/README.md)

`--pipe-bay-latest-observation` 是另一条选配。它沿用原 RTAB-Map 关键帧运动门和 2 Hz 处理上限，只允许最新的实际立体观测作为临时占据图输入，而不把旧地图盖上新时间戳。同一密封录包测试中，最长地图空档从 9.19 秒降到 1.30 秒。旧录包真实艇位仍未满足起点证书。选项不与 `--pipe-bay-refresh-stationary-map` 混用，只有实测当前地图和位姿满足原条件才可推进。 [同包与占据体素对账](../evidence/phase3/b0-latest-observation-20261210/README.md)

`--pipe-bay-replan-on-native-map` 在每份新图上从当前精确准入位姿重搜，避免回头追旧路径的入口体素。同一份地图继续复用结果，原有准入、前视和碰撞都不变。#81 推进距离改善，但在艇体近处未知格导致当前脚印净空失证后安全停住，不能报在线绕管通过。 [同包消融与原生闭环复测](../evidence/phase3/b0-latest-observation-20261210/README.md)
