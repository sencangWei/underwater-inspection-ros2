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
