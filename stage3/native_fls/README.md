# B0 固定航向声呐联合优化试验

本目录构建独立的 SVIn2 回放程序。它复用第 145 轮 highlight 前端、双目、IMU 和压力配置。仅在此二进制中打开 B0_FLS_FRONT=1 时，ROS 订阅 Stonefish 竖扇 FLS 原图，Estimator 将声呐几何残差加入 Ceres。常规巡检入口保持原配置。每个进程只运行一个估计器和一次任务。

本试验假设正对单一静止表面、近水平、航向固定。初始前向在水平面上的投影作为法向。观测端点采用 FRD 杆臂 (0.24, 0, 0.04) 米加声呐水平投影距离。两次端点的世界坐标之差投影到法向，得到标量残差。6 毫米标准差和 Huber 阈值 1.5 是试验值。模型没有独立的横向或航向观测，也没有平面识别能力。转弯、跨面和移动障碍物不在适用范围。

收到当前图像后，用已收到的两次回波在上一图像时刻做线性插值。禁止外推，时间跨度最多 115 毫秒，两端距离跳变不超过 12 毫米。默认的双位姿对照模式在仍由滑窗持有的历史位姿中优先选取 4 至 8 秒前的观测。已边缘化的位姿会被剔除，转向或长时间缺测会重置历史，每个回波最多使用一次。声呐缺失时跳过因子。回放不启动外部 FaceTrack、控制器或四角测距。仿真真值仅在退出后用于评价。

加上 --plane 时，启动阶段在 2.5 秒内采集 11 组插值观测，要求端点在前向法线上的投影极差不超过 12 毫米。冻结中位观测的位姿和距离，启动 4 秒后每隔至少 450 毫秒对新位姿添加一次单自由度约束。参考值来自同一次运行，重复使用会产生相关误差，尚未估计其协方差。新回波只使用一次。水平航向和俯仰分别检查，避免把正常俯仰当成转向。航向偏差超过约 1 度、倾斜超过约 2.56 度、连续缺测超过 800 毫秒或距离突变会停用此参考，本轮不自动恢复。初始残差绝对值达到 72 毫米的单次观测被拒绝。该方案依赖启动时面对静止表面，未用于一般绕柱巡检。

在项目根目录运行以下命令。需要本机已验证的 stage2 构建缓存、历史编译命令和第 149 轮原始录包。/dev/shm 中的录包重启会丢失。OUT 应指向新的结果目录。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock-fls"
source stage1/bridge/setup.sh
export OPENBLAS_NUM_THREADS=1
CAP=/dev/shm/fls149.1XviR6
OUT=$(mktemp -d "$PWD/.local/fls-pair.XXXXXX")
python3 stage3/native_fls/build.py
python3 stage3/native_fls/check.py
python3 stage3/native_fls/trial.py "$CAP" "$OUT" off --sequence 149 --plane --domain 215
python3 stage3/native_fls/trial.py "$CAP" "$OUT" on --sequence 149 --plane --domain 214
python3 stage3/native_fls/trial.py "$CAP" "$OUT" score --sequence 149 --plane
```

评分检查退出码、相同程序和录包、从任务开始到结束的公共时刻（含暂停）、回波时间和独立重算的距离差。comparison.json 的 online 表示历史在线值，off 和 on 是本次回放值。位姿只使用初始时刻定义坐标系。原始传感器回放可检查实时算法的因果性，不覆盖 Jetson 算力或闭环控制。调度差异会影响结果，单次差异无法证明稳定收益。

两次成对回放分别写入同一目录下的 a 和 b。完成评分后对父目录执行 `python3 stage3/native_fls/report.py 结果目录`，生成未经平滑的逐帧误差图。灰色区间来自采集时的暂停事件，不表示回放执行了控制。评分导出的 task-errors.csv 含原生位姿在初始坐标系中的水平位置、真值和逐帧误差。

## 单柱双层绕行试验

`--guarded-sweep pier` 复用区域巡检的前 172 秒。指令时间 34–94 秒为上圈，112–172 秒为下圈，跟踪暂停不推进指令时间。采集使用 720p 双目 10 Hz、IMU 和物理步进 200 Hz、FLS 20 Hz，保留原版 SVIn2 控制。独立回放的 `--orbit` 开启圆柱残差，禁止同时打开 `--plane`。该模式只评估单个竖直圆柱，未解决多目标关联和跨场景重定位。

每个有效回波对插值到上一相机帧。用原生位姿和 FRD 杆臂将前向距离投到水平面，将端点按朝向分为 36 档，每档保留最近一条。至少 28 档有数据后检查二维分布、半径、径向残差和入射方向，冻结首次通过的圆柱。拟合不读取场景尺寸、巡检路线、时间窗口或真值。之后只有连续三次一致的观测才允许加因子，每次间隔至少 400 毫秒。每条约束只含一个标量，即当前端点到圆心的水平距离减去拟合半径，标准差试取 12 毫米，Huber 阈值 1.5。冻结模型存在相关误差，不能将半径拟合精度或层间一致性视为绝对定位精度。

先从项目根目录运行上述环境和编译步骤。下例新录一次并比较两个开关，采集期间不要读取 SQLite。按半速采集时，回放速率 1 对应半速仿真。第 151 轮四路并发以速率 2 回放时出现双目丢帧，评分排除有同步丢帧或输入时间戳不完整的结果。

```bash
CAP=$(mktemp -d /dev/shm/b0-orbit.XXXXXX)
OUT=$(mktemp -d "$PWD/.local/orbit-pair.XXXXXX")
bash stage3/native_fls/capture.sh "$CAP" 151
for pair in a b; do
  for arm in off on; do
    python3 stage3/native_fls/trial.py "$CAP" "$OUT/$pair" "$arm" --sequence 151 --orbit --rate 1 --domain 213
  done
  python3 stage3/native_fls/trial.py "$CAP" "$OUT/$pair" score --sequence 151 --orbit
done
python3 stage3/native_fls/orbit_report.py "$OUT"
```

评分文件 orbit.json 用仿真真值计算位置误差与绕行覆盖角。径向和切向方向取自场景柱心与真值位置。另用各自输出位姿在实际回波时刻插值，将上下圈各自独立拟合成圆，报告中心间距。两圈都保留在各自算法的同一坐标系中。orbit.csv 包含逐帧误差和指令进度。声呐回波的距离、时间以及重复使用检查在 orbit_audit.py 中完成。

运行 `python3 stage3/native_fls/orbit_report.py "$OUT"` 生成误差曲线和主柱回波截面。每个结果子目录包含 orbit.csv、orbit.json 及 profiles.png，每个开关子目录下的 observed-profiles.csv 记录用于拟合的原生回波端点。中心间距仅反映两层自洽性，用来约束下圈的上圈拟合也会影响该指标，应结合真值误差阅读。

### 绕柱自适应权重试验

在同一份已封口的绕柱录包上，使用新 OUT 目录，在上述绕柱命令中给 off 和 on 添加 `--adaptive`，回放速率保持 1。只在启用圆柱因子时改变其标准差。每次加入因子之前，以相邻径向残差之差更新噪声方差估计，系数为 0.15。发生断流或重新获取柱面时重置估计。另设 4 毫米标准差下限分量，并按入射角增加 32 毫米乘以入射角正弦平方的分量。三个分量的方差相加，最终标准差上限为 24 毫米。每条约束的权重在加入时固定。Huber 门限和其余筛选条件不变。

上述参数是单柱仿真的实验值。连续观测间的相关性可能低估噪声，倾斜表面、多目标和浑水尚未验证。运行 `python3 stage3/native_fls/weight_comparison.py 固定权重结果目录/a 自适应结果目录/a`，核对录包、配置、时间戳和关闭组输出，并生成三组对比图及每次加入因子时的权重。相对信息量以 12 毫米为基准，未计入 Huber 降权。

### 固定强权重对照

以第 151 轮自适应组任务内的 212 条标准差计算 `1/sqrt(mean(1/sigma**2))`，得到 4.578821 毫米。固定组取整为 `--orbit --fixed-um 4579`，独立采集沿用这个值，不根据新数据调参。省略选项时仍为 12000 微米。固定参数与 `--adaptive` 互斥。该方法匹配第 151 轮 Huber 和几何投影前的平均标量信息量，不能保证每个方向的有效信息量相等。

用同一录包运行关闭组、固定组和自适应组。关闭组可供两个比较共用。分别评分后执行
`python3 stage3/native_fls/weight_comparison.py "$FIXED" "$ADAPTIVE" --output "$RESULT"`。
检查 weights.json 内的控制轨迹一致性、因子时间和支持回波是否相同，以及初始 Huber 降权数量。初始降权统计只在因子加入时计算。独立采集的等效标准差只用于事后诊断。全程定位误差和下圈水平 P95 对照真值评估，柱心偏差另列。

### 在线双层绕柱

使用第 152 轮复验的自适应二进制，在已配置的 FLS 桥接环境中执行。默认 capture 模式和上面的回放试验保持原样。

```bash
CAP=$(mktemp -d "/run/user/$(id -u)/pier.XXXXXX")
bash stage3/native_fls/capture.sh "$CAP" 153 live
RUN="$CAP/B0_svin2_rear_pillar_survey_153"
OUT=$(mktemp -d "$PWD/.local/live-orbit.XXXXXX")
PYTHONPATH=stage3:stage4 python3 stage3/native_fls/score_online.py "$RUN" "$OUT"
PYTHONPATH=stage3:stage4 python3 stage3/native_fls/export_online.py "$RUN" "$OUT"
```

live 模式以 B0 单主墩、双层预设航线为限。SVIn2 同一进程接收竖扇 FLS，旧机械声呐 YAML 开关保持关闭。传感器配置标记相应功能是否打开，实际生效看 online.json 的任务因子数、控制器收包时间戳匹配数及后续水平推力指令。只有同一时钟下的反馈进入控制。真值仅供采集完成后评分。启用前检查记录的上游版本、原生二进制散列和回放设置，重新构建后如散列变化需重新验证。四角测距不参与定位与建图。

本模式不写单独的双目回放包。主录包保留 FLS 图像、IMU 和反馈。native.ply 为在线发布的最新体素点云，viewer.html 显示任务内按时间归档的实际观测点，保留重复观测。页面原场景单独显示。层间柱心差由原生位姿与回波重算，衡量局部一致性，不能代替水平定位误差。

### 在线导航地图旁路

在上面的 live 模式运行时，等 config_snapshot/robot.scn 生成后，用相同环境并行启动。NAV 必须是新目录。结束后运行报告脚本。

```bash
PYTHONPATH=stage3:stage4 python3 stage3/native_fls/navigation.py "$RUN" "$NAV" --snapshot
PYTHONPATH=stage3:stage4 python3 stage3/native_fls/navigation_report.py "$RUN" "$NAV"
```

仅使用在线融合后的 stage3_odom 位姿。沿用已提交的声呐与双目文件顺序，旧观察器日志只提供提交时间，不应用平移修正。声呐只沿有效射线更新自由空间。体素边长 10 厘米，每约一秒仿真时间查询前、左、右各 50 厘米目标。路径搜索允许未知格带代价进入候选路线。strict_path 需要机体净空。probe 是从静止以 5 厘米每秒试探目标方向的几何检查，未使用实际速度和四角测距。候选路线和试探结果均不发控制指令。

coverage 统计新扫掠到的未知列中尚未确认的体素。no_ray 表示没有保留的射线或端点证据，weak_only 为仅有弱观测，measured_pending 为有观测但仍未知。同一体素可被不同时间和方向的查询重复统计。query_ms 仅统计局部截取、三方向规划与几何检查。全局 grid.npz、ESDF 与 HTML 在结束时导出，实际规划查询使用当前局部图。

### B0 short translation audit

Run with the ROS environment and stage3 and stage4 on PYTHONPATH.
`python3 stage3/native_fls/audit_clearance.py RUN NAV_DIR OUT` needs the raw bag,
native mapping packets and NAV_DIR/coverage/routes.jsonl. It replays map prefixes
and compares the recorded obstacle decisions with a diagnostic equipment sweep.
No commands or route approvals are emitted. Candidate assumes zero drift. Actual
uses time-matched feedback and IMU, with the four corner sensors as vetoes only.
The 0.035 m vertical travel budget over the constant-speed stopping horizon is
an experimental screen. This does not model general 3D motion or certify safety.
Repeated unknown counts are per query and vary with checked volume.

The audit also compares independent-margin screening with reconciled stereo
history. Only the latter can retire a single-view optical endpoint from the
equipment veto after negative odds and two or more subsequent near crossings.
Sonar, independent views, pending weak endpoints and occupied cells retain
their veto. The archive itself is unchanged. A one-metre preview checks the
goal voxel for obstruction. Lateral options require a half-metre route proposal
and a clear short step under the logged motion guard. These are offline
candidates only. Recheck after each actual movement.

### Stonefish 清水定深右移验证

使用 `bash stage3/native_fls/capture.sh <空的临时目录> <轮次> detour` 运行。
仅此模式启动 live_detour.py。前段是有界参考接近，前进参考最多 1.8 米。
切换后不再恢复脚本前进。控制器复用深度、航向、反馈失效处理与场景接触中止。
每次决定向右移动都要匹配地图时间、位姿、坐标系、四角测距、IMU 和运动范围。
前方 1 米目标被占用膨胀区阻挡时才查询右移，右侧半米路线只用于提议。
按 2 cm/s 重新检查实际短步及制动范围，右移达到 45 cm 后禁止继续向右给速。
这条测试分支还没有实现绕过主墩后重新并入原航线。

第 158 轮测试了九点小簇规则。第 159 轮起，若双目点的九点邻域落在 2.5 cm 内，
且 2.5 到 9 cm 之间没有其他点提供表面延续证据，则按弱观测处理。保持弱命中记录，不能由此清空未知空间。该实验仅在此分支启用。
仅当运动远离左侧疑点，且疑点整格在带余量的机身外，允许它不触发外圈否决。
声呐与已确认占用仍保留整圈拦截。真实传感器的适用性尚未验证。

使用 `python3 stage3/native_fls/score_detour.py RUN trace.csv` 在结束后核查。
右移记录在决策变化或定期采样时生成，不能当作独立避障次数。
录包真值只用于评分。completed 仅表示仿真结束，须另查实际推力和横向位移。

第 160 轮的定深右移试验启用了分轴检查。主动轴保留整段制动距离。
无驱动的轴用 0.25 秒指令周期加 0.60 秒反应时间的匀速漂移与制动距离估计偏移。
只有本次偏移合量不超过 10 mm 且完整扫掠未碰到有效端点、确认障碍或地图边界时，
才允许将该偏移计入已有 35 mm 余量。主动轴新进入的条带仍需自由证据。
对左侧未确认光学疑点的退让检查另行计入反向漂移的制动距离。
该估计仅适用于这里的清水无流低速测试，未验证水流或实机条件。
地图生成间隔下限改为 150 ms，仅在前瞻目标受阻时求解右侧路径，过期阈值仍为 500 ms。

score_detour.py 根据决策变化计算右移指令时长。遇到跟踪丢失或超过 350 ms 的
报告间隔会截断连续区间。指令时长、真实位移与完整绕行验收分开统计。

### 停车观测和提前补扫

第 161 轮起，detour 另存低频左目灰度图供 FaceFlow 使用。SVIn2 仍提供实时位姿。
固定航向接近静止表面后，StationObserver 从 FLS 正面测距和双目系统的左目时序特征
估计前后与横向运动。仅在短步受阻且现有反馈和地图有效时使用该参考抑制停车漂移。
失去观测、跨时钟或角度不符时回到原速度阻尼。每次重新发出右移指令会清除停车锚点。
这些观测不写入位姿后端或地图。移动表面、明显斜入射和有流环境尚未验证。

第 162 轮使用 capture.sh 的 prescan 模式。沿用 detour，额外在前进参考 0.36 m
处暂停推进参考 20 秒，目标航向向右平滑转至 24 度并回正。扫描动作核对地图、
整圈障碍、角速度和四角测距。转艏几何可见不保证有效回波，需核对每个目标格的实际穿越。

### 第 163 轮的孤立弱命中实验

仅 prescan 模式的右移短步使用此规则。原始命中、自由空间和全局地图的状态保持不变。
只有已经判为自由、曾有双目及声呐可信穿越、至少四次近距离穿越且没有强端点历史的格子，
才允许比较弱命中与历史自由证据。9 cm 邻域内含自身最多两个双目点才计为孤立。
同帧按格去重。自最后一次可信穿越起，每个孤立命中帧抵消两次自由证据，
抵消后至少剩四次自由证据才保留短步资格。连续第三帧或出现非孤立命中时恢复否决，
直到后续可信射线穿过。该权重为清水无流静态场景的试验参数，未标定动态障碍物的漏检率。

运行 python3 stage3/native_fls/replay_weak.py RUN NAV_DIR 复查。需要同轮 diagnostics.jsonl
及原始传感器和建图记录。每个时刻先复现原规则的零漂移判定，再以同一帧历史和
当时的反馈速度比较两个短步判断。该工具不向机体发送指令。

### B0 小点团隔离复查

启用 check_isolation 时，紧凑点团需要在 2.5 cm 核外、原深度邻域内获得支持。
邻域半径为 min(0.09, 0.01 + 0.035 × 深度)，单位为米。此判断只限制局部支持距离，
不保证点团拓扑连通。无支持的点仍作为待确认端点，声呐邻域佐证规则保留。
未针对细缆、薄板或动态目标标定。

旧轮次 160–163 已冻结 paired-weak.json。使用
`python3 stage3/native_fls/replay_weak.py RUN NAV_DIR --islands`，以历史加权判断为基线，
按原时间戳重新融合并写入 paired-islands.json。旧日志与新地图不再逐帧等价。
只有新采集的匹配版本才用默认模式。两种回放都不能替代实际闭环运行。

第 164 轮已应用深度半径限制，仍有两个近距离小点团合计达到 9 点。
从第 165 轮起，有相机内参时按 live_pillar_cloud 的 6 像素步距回投影，在有效深度样本上
统计八连通区域。仅在局部半径不超过 4.5 cm、半径外至 9 cm 内无其他样本时，
要求本区域至少有 9 个像素采样。避免将稀疏柱面上的采样间隙一律当作孤立点。
此规则只作用于启用 check_isolation 的路径。第 160 轮未保存内参，仅运行三维检查。
第 164 轮也用 --islands，基准为该轮的深度半径版本。

### B0 预扫中的低回波帧

从第 166 轮起，只有 detour-prescan 的原生导航试验保留没有强端点的声呐帧。
每帧仍需匹配同一时钟域的里程计，采用原有时间间隔上限，禁止外推。
有位姿的空帧记录在 fls_cloud，xyz 与 free_ends 均为空，计入 pose_only，
不触发声呐定位候选、表面跟踪或机体经过标记。sweep_shadow 记录仅推进文件读取时间。
这些帧可用于已有的定点预扫转向检查，不能作为右移依据。未查询地图的控制周期
将 map_ns 记为空，避免把上次查询的时间戳当作当前判断的输入。

### 未知空间拦截后的恢复试验

定深 B0 预扫模式接管后，首次 unknown_new 会锁住右移恢复。正常短步判定始终先执行。
仅在它允许时，第二次检测把纵向前后边缘各扩展 3.5 cm，降低格子边界来回切换的影响。
两张同一时钟域、先后不超过 500 ms 的不同地图连续通过后才恢复。
任意拒绝立即中断累计，重复读取缓存不增加次数。该门槛不写回地图。

StationObserver 的横向光流跟踪每隔至少 3.5 秒在已确认的匹配帧上尝试更新参考图。
保留累计横向修正量，候选点不足则沿用原参考。声呐跟踪中断后禁止重新建锚。
该观测仅给低速停车控制使用，未写回 SVIn2 或导航图。

### 预扫短步中的单帧小亮斑试验

第 168 轮的停车检查中，同帧三个双目弱点投影到同一小亮斑。
仅在开启 check_isolation 时，检查同格三点是否满足以下条件。

- 每点 9 cm 内只有这三点，包围盒对角线不超过 12 mm，投影是步长 6 像素的三角采样。
- 完整 23×23 灰度窗口内，中心亮区比中位数高 50 以上，面积 12 至 144 像素，
  形状紧凑且不触边。无灰度、无内参或长线状亮区沿用原判断。
- 双目和声呐均有穿越记录，近距穿越至少四次，分数已到 −8，无强命中和待处理连续弱命中。

符合条件时保留 pending_weak，一次用完两次孤立弱命中额度。
在下一次可信穿越前再出现弱命中就恢复拦截。声呐端点仍拦截。
该例外只影响短步查询，不能把未观测区域标为自由。用 replay_weak.py 的
--islands 选项核验同一录包，重复查询次数不能当作独立障碍物数量。
亮斑没有物体类别标注，不能据此认定它是悬浮颗粒，也未验证实水细线的漏检率。

### 预扫时的集显负载

运行 `bash stage3/native_fls/capture.sh "$root" "$seq" prescan 5` 可以把观众窗口的
刷新上限设为 5 Hz。第四个参数可选，支持 5 和 20，省略时沿用原设置。
该参数只控制预览显示，不改传感器请求频率、物理步长或定位门槛。
在 run.log 检查 STAGE1_SPECTATOR，在 config_snapshot/graphics_env.json 核对显式设置。

对照试验应记录后台图形负载及窗口状态。录制中只读 pilot.jsonl、feedback.jsonl
和 run.log 等文本文件。等录制进程退出，确认 summary.json 和 raw/metadata.yaml
已落盘，再查 SQLite。相同时间戳的 /clock 接收时间到 STAGE1_STEREO 发布日志
之间包含调度和回读，不能直接用作 GPU 渲染耗时。

### B0 预扫右移的设备外形检查

第 174 轮在默认矩形扫掠因新增未知空间而拒绝时，再按 B0 仿真安装位置
分开检查两块重叠区域。机身从后方 0.235 m 延伸到前方 0.24 m，半宽 0.2875 m。
前部设备向前覆盖到 0.30 m，半宽取 0.20 m，覆盖 y=±0.06 m 的双目光心。
两块均保留 35 mm 位姿余量，恢复时前后各再加 35 mm，并按原制动距离检查。
外形覆盖依据为仿真模型，移植到实机前需核对外壳与支架尺寸。

只对定深、带阻尼的右移短步启用，沿用被动漂移不超过 10 mm 的条件。
原完整矩形对强端点、已占用和出界的拦截优先。任一分块有新增未知区域仍拒绝。
这项检查不改动体素分数、弱命中历史和四角避障逻辑。
