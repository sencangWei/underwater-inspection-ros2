# Humble DWB 定深旁路

从项目根目录执行。只读取仿真记录和相机标定，调用本机 dwb_core 库。没有推进器接口。每个查询独立从静止、零航向开始，坐标沿用 sweep_shadow，正 Y 指向左舷。未使用真值。运行时固定 80 × 80 格，分辨率 0.1 m，在初始化打分插件之前确定尺寸，避免改变尺寸后插件队列缓存越界。

```bash
source /opt/ros/humble/setup.bash
cmake -S stage3/dwb_shadow -B /tmp/rov_dwb_shadow -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build /tmp/rov_dwb_shadow -j2
dir=evidence/phase3/dual-piers-20261212/trials/site59/research51/local_trials
python3 stage3/dwb_shadow/replay.py /tmp/rov_dwb_shadow/dwb_probe "$dir/B0_svin2_rear_pillar_survey_63" /tmp/dwb63.json
```

## 记录与限制

- 固定深度投影，沿用四向检查的高度范围、可疑障碍阈值和水平膨胀。DWB BaseObstacle 在膨胀图中检查中心点。只有整列自由才归为自由。未执行漂移、四角测距和制动授权。
- 合成测试用已有 A* 产生左右绕行参考路径。对比整段路径和截取前六点，检查第一条速度指令。封闭测试刻意传入不可行参考线。直行仍有约 0.71 cm/s 侧向分量，需进一步验证评分并列时的偏差。
- 第 63 轮按原始传感器事件顺序重建控制器使用过的 36 张不同地图，以当时路线的 XY 投影为参考。三个副本仅改变未知格的代价，分别为 255、180 和 0。原地图不变。结果在同目录 dwb63.json。
- 36 张严格图全部拒绝，代价 180 与 0 的速度向量逐张一致。这一批数据中常量惩罚未改变速度选择。不能用其作为近场授权。计时仅包含插件计算，排除建图、进程通信和执行器。
- 后续应比较动作方向上的实测有效视距和停车距离，并验证转向过程的机体净空。需另测实时闭环，不能从这些独立指令推导到达率。

## B0 实时接入

在上面的构建完成后，使用已有试验入口。以下命令分别对应无先验、已知净空短时对照和延长对照。替换轮次及输出目录可保留既有记录。只用于隔离的 Stonefish B0 清水无流仿真。

```bash
source evidence/phase3/b0-native-repeat-20261212/test-env.sh
f=evidence/phase3/dual-piers-20261212/trials/site59/research51
export DWB_PROBE=/tmp/rov_dwb_shadow/dwb_probe
scratch=$(mktemp -d /dev/shm/local-pass.XXXXXXXX)
unset B0_KNOWN_LAUNCH B0_LAUNCH_DURATION
bash "$f/run_local.sh" "$scratch" 64 4 0.5 area
B0_KNOWN_LAUNCH=1 bash "$f/run_local.sh" "$scratch" 65 4 0.5 area
B0_KNOWN_LAUNCH=1 B0_LAUNCH_DURATION=36 bash "$f/run_local.sh" "$scratch" 66 4 0.5 area
for run in "$scratch"/B0_svin2_rear_pillar_survey_*; do python3 "$f/score_local.py" "$run"; done
```

在线进程每次从控制器获取最新准入的 SVIn2 位姿和速度。探针按 FLU 输入和输出，转换回 NED 后经限速、姿态、深度、时效和四角测距检查。DWB 的未知代价 180 只用于候选排序。执行端独立检查机体包络和制动范围。制动模型沿用 rolling_motion.py，按 0.25 秒刷新间隔额外预留行程，按速度上限 5、4、3、2、1 cm/s 逐档检查。不满足时禁止推进。反馈丢失、过期或 DWB 拒绝时不切回旧的四方向指令。

已知净空对照单独声明以第一次合格局部估计为原点的下水区。前向 [-0.75,1.25] m，横向 ±0.85 m，垂向 ±0.65 m。整个预测包络位于此区时允许使用该先验，仍执行占据和近障否决。它不写入地图。这个假设只用于检验执行链，不能用于未知水域。无先验模式没有这一条件。

原始真值仅由 score_local.py 在任务结束后读取。程序到达事件、相对任务开始点前进 0.5 m 的实际水平误差和最后 2 秒速度分别记录。任务计时结束不代表到达。

第 66 轮保留纯 DWB 末段基线。第 67 轮起，已知净空对照在距目标 25 cm 内使用连续坐标的比例速度控制，限幅 5 cm/s。只有 DWB 给出朝向目标的有效速度才启用，仍经过制动空间和近障检查。日志中 raw_ne 是 DWB 直接输出，v_ne 是末段处理后的候选值，terminal 表明当次是否切换。无净空先验时此功能关闭。复现第 66 轮可用该轮 config_snapshot/dwb_shadow/live.py 作为基线，现有代码按上面的 36 秒参数运行的是第 67 轮逻辑。

判读指标时注意，任务开始前先生成地图目标，位置反馈在任务开始时可能已不为零。程序到达判定使用估计位姿与原目标的三维距离。事后评估以任务开始时的真值位置为起点，检查水平前进 50 cm 的误差。两者不等价。位移差统计按控制日志时间插值真值，只消去初始位置，未拟合轨迹。

## 后续对照更新

上文第 64–67 轮描述的是各轮当时实现。复盘必须按各轮 config_snapshot 选择版本，并使用独立新目录。当前 36 秒已知净空对照执行第 72 轮逻辑。

- 第 68 轮在 7.5 cm 范围内切换位置回正，保留 2 cm 死区。单靠 SVIn2 速度与位置仍会反向漂移。
- 第 70 轮引入前方竖扇的相对测距。末段依赖 DWB 的方向和路径点数，接近目标时曾出现反向命令。
- 第 72 轮只在明确声明的 B0 静态净空区中，检查当前声呐剖面是否有至少 15 个紧密回波，使用前向距离中位数相对首次观测的变化。距目标 18 cm 内由测距闭环接管纵向，速度来自最近 1 秒量测的斜率。侧向仍由 SVIn2 反馈。保留时效、制动范围、占据和四角检查。此时 AT_GOAL 允许小幅位置修正。没有对 SVIn2 轨迹做回写。只适合持续看到同一静态面、近似垂直入射的短程固定航向对照，不能保证目标切换或斜墙场景有效。
- 第 69、71 轮在隔离仿真中运行可选的无先验前探。第 71 轮用通过左右匹配的双目点计算两眼的视线，补充原左眼射线的方向统计，不新增地图自由体素。左中右各分上下两个区，要求每区有至少两个不同格的观测支持。近场保留未知，任一近场命中否决。首次合格后允许至多 5 秒、速度上限 0.02 m/s、估计位移加制动预算不超过 0.10 m。该姿态下仍有未观测的空间，不能据此判断没有障碍。严禁作为实机安全策略。

仅在上文隔离仿真中重现前探，需取消 B0_KNOWN_LAUNCH 和 B0_LAUNCH_DURATION，使用 B0_BLIND_PROBE=1 运行 run_local.sh。常规无先验仍保持完整的制动空间检查。诊断脚本 diagnose_hold.py 事后读取真值与反馈，按控制报告时刻采样，不参与控制。运行前确认没有同时占用 ROS 域 211 的仿真。

## 第 74 轮起的局部定位对照

B0_FACE_TRACK=1 启用定航向静态前向面的相对位移约束。它只在本次短程 B0 局部建图进程中运行，未修改 SVIn2 内部状态和原始里程计。face_track.py 从声呐点相对传感器的位置获取距离，消除传感器相对机体的安装偏移，以同一面的前向位置不变为观测条件。只更新 X 偏差，保留原始 Y、深度和航向。信号中断超过 0.6 秒后保留已有偏差并重建参考，丢失轮廓或不合理跳变会停止授权。固定视角不能排除运动物体或缓变的表面切换，不适用于转弯绕柱。

局部地图按事件顺序在射线积分前应用当前偏差。frame_shift 是原始坐标系平移，shift 是包含当时声呐偏差的观测平移，目标保留在原始参考系。score_face.py 只有在生成或读取完定位结果后才读取真值。在线轮逐帧核对写入的起点与重放值。指标是任务内规划时间戳上相对首个样本的水平位移误差，无轨迹拟合。score_local.py 中 final_estimated_ne 仍对应原始反馈。第 76 轮起，已知下水区的声呐末段控制在 DWB_CLEARANCE 制动时也使用新鲜测距速度，保持零目标速度。

第 75、77 轮为隔离仿真无先验前探，连续前探并非已知安全。每个新双目时间戳更新一次局部 10 cm 预算，同时保留 20 cm 总包络和 1.25 秒时效上限。要求当前视线覆盖六个方向区，并通过近场命中与四角检查。第 77 轮只在这条直行测试分支关闭 DWB 横移采样。普通导航分支仍保留全向 DWB。该模式不应直接用于实机。

复现当前两条分支时，在前文编译环境中为各次试验分配新的输出目录和编号，分别设置以下变量，不能混用。

```bash
unset B0_BLIND_PROBE B0_ROLLING_PROBE B0_KNOWN_LAUNCH B0_LAUNCH_DURATION
B0_FACE_TRACK=1 B0_KNOWN_LAUNCH=1 B0_LAUNCH_DURATION=36 bash "$f/run_local.sh" "$scratch" 76 4 0.5 area
B0_FACE_TRACK=1 B0_BLIND_PROBE=1 B0_ROLLING_PROBE=1 bash "$f/run_local.sh" "$scratch" 77 4 0.5 area
for run in "$scratch"/B0_svin2_rear_pillar_survey_{76,77}; do
  python3 "$f/score_local.py" "$run"
  python3 "$f/score_face.py" "$run"
done
```

### Rolling probe timing (78–81)

Use the run 77 environment with `B0_STEREO_2HZ=1` for 0.5 s cloud spacing.
Runs 80 and 81 also set `B0_LAUNCH_DURATION=24`. The rolling probe
latches when estimated displacement plus the 6.4 cm stopping allowance
reaches 20 cm. Distant optical-only warnings cap speed at 1 cm/s.
Run 81 uses the last second of uninterrupted frontal sonar ranges for
longitudinal damping at budget end only. Invalid or old rates fall back
to odometry. This assumes a static frontal surface and fixed heading.
The trials exercise partial visibility with no declared launch clearance.
They do not establish collision-free operation or obstacle bypass.

### Fixed-depth detour observer (82–83)

Build dwb_probe as above. Start the 24 s run 81 configuration with a new
sequence. Once fls_cloud/status.json exists, in a second terminal with
the same test environment run
`python3 stage3/dwb_shadow/detour.py "$run" "$run/detour" --follow`.
Use a new output directory. Without --follow only the route is replayed,
as the latest odometry file cannot represent historical control samples.

The observer uses an independent probability map and DWB process on domain
215. The local goal is 5.6 m forward at held depth. Unknown columns carry
a planning penalty and are checked separately by the unchanged 3D stopping
test. No command goes to the pilot. Run 83 adds a finite route switching
cost and disables reverse body-X sampling. The original straight-probe
pilot remains the sole source of movement. Run-specific files are in
config_snapshot/dwb_shadow. Timing covers local crop through DWB query,
excluding sensor processing and map integration.

### Fixed-depth near-field checks

Normal DWB translation and the detour observer call near_field.check_motion
with a map XY command, drift and yaw (+Y port). Stage 4 computes intersections
of the yawed 0.46 × 0.52 m half-extent safety box swept through one refresh
and braking. The vertical band remains −0.42 to +0.32 m. Occupied or high
confidence suspect columns veto the full sweep. Unknown columns in the
new sweep also veto. In the initial box, uncertainty past the approaching
equipment edge (0.235 or 0.2875 m) still vetoes. Columns counted in
other_initial_unknown stay unknown. No grid writes or inferred clearance.
This assumes constant yaw during a step, not simultaneous turning and driving.
The separate straight visibility experiment and declared launch control
comparison retain their own admission rules. The scan-only pilot cannot
translate. Four corner measurements remain independent controller vetoes.

Run research51/audit_near_motion.py from the B0 test environment to regenerate
research51/near_motion.json. The two recorded inputs lack synchronized DWB
velocity and heading pairs. Each query assumes rest and a 0.01 m/s test
speed. Bearing is estimated from the sensor arm. Trial 83 uses recorded
candidate directions, trial 85 queries the initial starboard axis. Both
also check the instantaneous bow. The optimistic field is a counterfactual
copy for measuring coverage, never a control input. Sector counts are
stereo visibility diagnostics, not swept-volume authorization.

### Post-turn partial visibility (87)

Use the isolated B0 launcher with B0_SCAN_SIDE=starboard, B0_SCAN_PROBE=1,
B0_STEREO_2HZ=1 and B0_LAUNCH_DURATION=36. Leave DWB_PROBE, B0_FACE_TRACK,
B0_KNOWN_LAUNCH, B0_ROLLING_PROBE and B0_BLIND_PROBE unset. Without the
new marker the 24 s turn-only mode is unchanged.

The trial commands a single forward attempt after reaching the turn setpoint.
It samples the preceding map in the current heading, admits a 1 cm/s
request for at most five seconds and reserves braking inside a 12 cm
estimated displacement budget. Permission expires during data gaps. Repeated
attempts do not reset the deadline. Partial visibility is intentional here:
12 free voxels, 24 supported voxels and the six stereo sectors are experimental
thresholds, not a verified swept volume. Missing echoes do not clear water.
Four fresh corner streams are required. Short echoes veto motion, and no
corner data enters the map. This trial neither plans a detour nor authorizes
hardware. Score only after shutdown with score_local.py, diagnose_hold.py,
score_probe_timing.py, then score_turn_probe.py.

Run 88 additionally limits terminal low-speed braking impulse to about
0.61 N s, derived from the B0 drive model and the commanded speed.
Above 3 cm/s estimated speed the normal brake still applies. This is
a zero-current experiment. It cannot correct an erroneous velocity,
guarantee station keeping, or certify the 12 cm estimated budget.
Use check_probe_veto.py on each completed folder for separate offline
fault injection. The recorded scan never receives synthetic observations.
