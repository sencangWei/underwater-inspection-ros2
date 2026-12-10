# 现场演示 · 云端分段排练与整场验收

## 2026-12-10 云端分段演示

这场演示由云服务器直接发程序手柄，不依赖远程桌面或操作员网络来执行松杆。各片段都是现场仿真，反馈源和速度不能混报。

最新分段复跑用 B0 建图 #84、P01 绕管 #02、B0 SVIn2 锁点 #120、T5 变流 #70。可展示双目、在线建图和原生地图的只读三维查询，再展示 0.60× 的 SVIn2 锁点，以及实际绕管和变流锁点两个明确标注的真值控制对照。实时建图可使用 `--pipe-bay-light-recording`，保留相机实际采集、建图和显示，只不录左右目全分辨率图像。相机复放与帧级性能验收仍需完整录包。 [分段证据与截图](../evidence/phase4/segmented-demo-20261210/README.md)

| 片段 | 现场看什么 | 已验证边界 |
|---|---|---|
| B0 原生 720p 建图 | 实时相机、IMU、Bar30、逐束 Ping360，原生 3D OctoMap、占据图俯视投影、三维查询剖面 | #98 在 0.60 倍墙钟下记录 62 条三维地图，四次查询为两次 STOP、两次三维通过，定深均 STOP。ROV 按采集航线运动，在线查询只读，不驱动推进器。 |
| P01 绕管跟踪 | 同深路线被挡，规划器生成下潜绕行路线，Stonefish 中的艇跟随，计划与实际轨迹并排显示 | 已知地图和真值位置反馈，专测控制，不是在线建图闭环。云端 #01 无碰撞，最小艇体净距 0.235 m，到达误差 0.118 m。 |
| B1 锁点后抗流 | 前推、松杆、刹车、拉回、保持。确认锁点后向东注入 0.30 m/s 水流 | 真值反馈对照。云端 #11/#12 从水流确认后均保持至少 10 仿真秒，峰值偏移 12.10 ± 0.02 cm，10 秒偏移 1.24 ± 0.01 cm（n=2，样本标准差）。 |
| B0 SVIn2 锁点 | 原生 720p、同一程序手柄，显示控制状态和估计新鲜度，末尾对照独立真值审计 | 云端 #102，0.60 倍墙钟，真值仅录包供离线评测。10 仿真秒保持窗口峰值 5.06 cm，末值 1.43 cm；单次功能演示。 |

浏览器只读。当前桌面 SSH 转发端口为 **8769**（建图）、**8767**（绕管）、**8765**（B1 抗流）。面板显示 `/clock` 实测倍率、各通道收包频率和源时间年龄、三维查询的起点类型与未准入原因，以及同一锁点的水平反馈偏移曲线。曲线标注真值反馈对照或 SVIn2 控制反馈，均不替代独立精度审计。两目分别缩小及限帧用于展示，不影响原始 1280×720 双目录包及 SVIn2，不作左右目源戳同步证明。预览停更 3 秒不再返回旧画面，监视器状态文件停写 3 秒也会退出实时显示。

用云端仓库根目录和已部署的 `activate-720p.sh`，换未占用的序号逐段跑。不要并发运行重载的建图和锁点。监视器的 `--pilot-log` 与 `--query-log` 必须指向当次目录，ROS 域亦需对应。原速 720p 的反馈过期问题仍未通过，不通过放宽 250 ms 准入或切换真值掩盖。

```bash
source /root/autodl-tmp/stage4/activate-720p.sh
qr=evidence/phase3/T2_svin2_full_target_qr_build_01/summary.json
off=.local/stage4-offscreen-loading-02/build_provenance.json
pace=.local/stage4-hold-pace-probe-01/build_provenance.json

# 分别运行，替换 SEQ, PIDSEQ, HOLDSEQ, ESTSEQ 为各自未用的序号
python3 stage3/run_b0_multiview_survey.py --cross-pipe --pipe-functional-bay \
  --pipe-bay-floor-look --pipe-bay-live-map --pipe-bay-live-query --pipe-camera-height 720 \
  --pipe-demo-estimator-budget --pipe-demo-paced-build "$pace" --pipe-offscreen-core-build "$off" \
  --pipe-full-qr-build "$qr" --pipe-native-cpus 2,3,4,5,6,7 \
  --pipe-aux-cpus 12,13,14,15,16,17,18,19,20,21 --pipe-dispatch-on-pair --sequence SEQ --domain 212
python3 stage4/run_known_pipe_tracking.py --sequence PIDSEQ --domain 215
python3 stage4/run_b0_hold_smoke.py --physics-only --case B1 --current-after-hold \
  --sequence HOLDSEQ --domain 210
python3 stage4/run_b0_hold_smoke.py --case B0 --feedback-source svin2 --camera-height 720 \
  --demo-estimator-budget --dispatch-on-pair --trace-visual-support --svin2-full-qr-build "$qr" \
  --render-core-probe "$off" --omit-stereo-gpu-trace --wall-timeout-s 180 \
  --wall-pace .60 --paced-simulator-build "$pace" --sequence ESTSEQ --domain 214
```

重跑时，监视器与运行命令分开启动。以下以云端建图为例，其他片段换各自的证据目录和 ROS 域，省略查询日志。若要看实际艇位查询，改用本次目录里的 `live_3d_actual_start.jsonl`，固定起点查询仍用 `live_3d_queries.jsonl`。已知地图跟踪和真值纯物理对照没有图像，省略 `--preview`。

```bash
source /root/autodl-tmp/stage4/activate-720p.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=212
ros="$PWD/.local/stage3-humble/root/opt/ros/humble"
export LD_LIBRARY_PATH="$ros/lib:$ros/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export AMENT_PREFIX_PATH="$ros:$AMENT_PREFIX_PATH"
export PYTHONPATH="$ros/local/lib/python3.10/dist-packages:$ros/lib/python3.10/site-packages:$PYTHONPATH"
run=evidence/phase3/B0_svin2_cross_pipe_survey_SEQ
status_dir=$(mktemp -d /tmp/stage4-live.XXXXXX)
status="$status_dir/status.json"
python3 stage4/live_demo_monitor.py --json-out "$status" --pilot-log "$run/pilot.jsonl" \
  --query-log "$run/live_3d_queries.jsonl" --quiet &
monitor_pid=$!
trap 'kill "$monitor_pid" 2>/dev/null || true' EXIT
python3 stage4/live_demo_web.py --status "$status" --port 8770 --preview --preview-fps 2
```

浏览器访问前，把云端的 8770 转发到本地回环。网页自身不提供控制入口。演示结束后，用 `audit_hold_smoke_truth.py` 对估计反馈的锁点试次做独立真值审计。

## 整场原速验收目标

整场目标是现场启动 Stonefish，使用原生 720p 双目和同一仿真时钟，在同一趟原速运行依次演示下列功能。视频、历史录包与旧图仅作备份说明，不能替代实时证据。

| 顺序 | 操作员看到什么 | 必须在现场核对 |
|---|---|---|
| 1. 传感器 | 左右目实时画面、IMU 姿态和加速度、Bar30 深度、Ping360 逐束扫出的扇区 | 每路显示源时间和实际频率或年龄，掉线和估计未就绪应可见。Ping360 不伪装成同一时刻的整帧。DVL／USBL 未接入时标记未接入。 |
| 2. 建图 | ROV 位姿、RTAB-Map 实时拼接、原生三维占据图累积 | 画面帧和地图更新都来自当前运行。回环修正地图，控制位姿使用连续的局部帧。未知区域不涂成自由空间。 |
| 3. 规划与跟踪 | 检查管道挡路。定深不通时，有实测净空则显示下潜、管下绕过、回到巡检深度的轨迹 | 显示计划轨迹与实际艇轨迹。仅在通过包络、净空及新鲜度后才授权跟踪，无覆盖就显示 STOP。预设航线移动只能演示建图，不能标成规划驱动。 |
| 4. 手动锁点与抗流 | 操作者接管后松手柄，界面依次显示锁存、刹车、回拉、保持，再显示来流与锁点偏移 | 记录松杆源戳、估计反馈年龄、实际锁点和限幅。先证明恒流 B1，之后再用流速、流向都变化的 T5 做展示。失去反馈明示退出，不切到真值补位。 |
| 5. 本轮精度 | 同一时间轴上的真值与估计轨迹、锁点偏差实时曲线，结束后给出峰值、10 秒偏差及在线更新率 | 真值只走只读评测，任何规划／控制节点不得订阅它。实时值按源戳配对，不用未对齐的最新两个值相减。单次演示值不冒充表 A/B 的五次结果。 |

岸上展示端可以用 RViz 或浏览器看云端传感器、地图、路径和状态。独显负责计算与渲染，无桌面模式不等于没有相机画面。需要第三人称和手动操作时，另接显示／手柄接口，性能数字仍在同一证据链上检查。

## 进入整场联调前的验证顺序

1. 4090D 原速 720p B0 的反馈源、时效、四路传感器、松杆控制状态和 GPU 都通过独立检查。2026-12-10 #94 已确认采集与渲染，尚未通过估计反馈时效，不能标作闭环。
2. 在同一云端部署并核对现有 Stage 3 功能湾和 Nav2。既有 #18 证明地图实时更新及只读三维查询，艇实际由采集脚本移动，因此尚需把安全的路径跟踪接入并验证接管／STOP。不要把历史 480p 结果变更标签为 720p。
3. B1 的锁后阶跃对照已通过。还要验证来流中松杆、DOB 开关对照及速度和方向都变化的 T5，不把锁后阶跃当作这些工况的结果。
4. 接只读实时评测页并和封包后审计对账。保存本次 run ID、各路状态、时间戳、截图、原始包与最终指标，不混用不同试次。整场成功至少一次完整排练，无录包替换、无静默降分辨率、无真值控制。

相关证据与入口见[原生 720p 启动](720p_gpu_handoff.md)、[本机真值预检](local_truth_validation.md)和[阶段三运行说明](../stage3/README.md)。
