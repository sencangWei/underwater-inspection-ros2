# 阶段三 · B0 点云与建图接线

按共享服务器《stonfish仿真验证SVln2》§5.3 先核对双目和逐束声呐。现有 B0 #15 录包以原速回放，无需启动 Stonefish 或飞控。此处没有地图控制权限、没有替换既有 A* 地图，也没有将 T2 水平候选当成三维位姿。

- `cloud_inputs.py` 严格同步左右图与 CameraInfo。仿真图已平行校正，原右目 CameraInfo Tx 为 0，按当次机器人快照里光轴与 0.120 m 基线恢复 `Tx=-fx·B`，原始录包不改。实机必须提供自身标定，不使用该仿真适配。
- 双目以 Humble `stereo_image_proc` 生成 `/stage3/stereo/points2`。本段 `--mapping` 回放用的是旧的 **MSIS 单波束声呐**（`/bluerov2/msis/last_beam`）：向 `/stage3/sonar/points` 独立发布每束有效回波，保留采样时刻；单波束扫描是垂直扇面中心投影，不观测高度或自由空间，不能当作完整 3D 点，不同时间的束不得使用最后一帧位姿批量落图。当前 B0 试验使用的 128 束 `optical_acoustic_fls`（`stage3/fls_profile.py`，128 beams × 256 bins、90° 垂直扇面、安装俯角 60°）有已知 3D 束向，回波 `ray × range` 包含高度；见 `stage3/live_opti_acoustic_cloud.py`、`stage3/fls_native_measurement.py` 与 `stage3/native_fls/`。它同样不进入图像同步回调，按各自采样时刻与位姿单独落图。
- `--mapping` 是 **B0 回放接线冒烟**。原始 `/tf`、真值里程计、控制指令不放进 ROS 图。只将同源时间且状态为全状态有效的 SVIn2 反馈变换为隔离的 Z-up / FLU `stage3_odom → stage3_base_link`，保留原戳、旋转协方差、不插值跨缺口。该局部帧不宣称地理 ENU。RTAB-Map 从修正后的双目图 + 同戳外部里程计生成点云和内置 OctoMap 投影。声呐（MSIS 单波束或 native FLS）目前只发布给审核/独立落图，不将回波送入与图像同步的 RTAB-Map 组合回调：FLS 20 Hz 与双目 10 Hz 不同步，数据格式也不是立体图像对；FLS 3D 回波应沿自己的采样时刻与位姿单独插入地图。
- `score_b0_clouds.py` 单独从磁盘读取真值配准到场景坐标，只用于诊断静止和慢速段轮廓。它不启动 ROS 节点，不将真值送入实时建图或定位。

依赖 ROS 2 Humble、stereo_image_proc、rtabmap_slam 及依赖，Python 使用已有 NumPy、SciPy、Matplotlib、psutil。此次缺失的 25 个包根据 APT 元数据下载并解包到 `.local/stage3-humble/root`，未改系统包，实测版本随证据归档。若使用另一主机，可传 `--runtime` 指定同布局的本地前缀，或在系统安装对应包后使用该节点组。

```bash
source /opt/ros/humble/setup.bash
python3 stage3/run_b0_replay.py evidence/phase2/stage2-acceptance-20261208/B0_svin2_15 evidence/phase3/B0_svin2_stereo_msis_NEW --domain 229 --mapping
python3 tools/score/score_b0_clouds.py evidence/phase3/B0_svin2_stereo_msis_NEW
```

默认复用该次阶段二快照里的本机 Fast DDS SHM。可用 `--transport default` 做传输对照。严格视差诊断参数用 `--stereo-profile strict-diagnostic` 单独试验，不改变 RTAB-Map 内部的匹配方法，也不是正式地图定版。

[阶段小结](../evidence/phase3/phase_summary.md) · [ROS 双目接口](https://index.ros.org/p/stereo_image_proc/) · [RTAB-Map ROS 节点接口](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/doc/rtabmap.md)

## 侧扫三维表面与按采样顺序的地图预览

三维面来自通过左右匹配和跨视角验证的深度。新帧只和已经到达的相机位置互证，不能用后续帧提前显示表面。通过复核的相邻有效像素才可形成三角网格，不补未观测区域。声呐回波另外用原始采样时刻落到局部坐标系，提供水平结构证据，不提供高度（此处指旧 MSIS 单波束；当前 native FLS 的 3D 束向包含高度）。

```bash
source /opt/ros/humble/setup.bash
python3 stage3/replay_incremental_surface.py evidence/phase3/B0_svin2_contour_survey_01 evidence/phase3/B0_svin2_incremental_NEW
python3 stage3/render_incremental_preview.py evidence/phase3/B0_svin2_incremental_NEW
```

输出关键时刻的地图、逐帧计时、浏览器动画、H.264 预览和最终三维点/面。算法只用现场采样和有效 SVIn2 反馈。回放的实际 CPU 时间与地图测量等待不同，均不等同部署后端到端延迟。回放预先解码录包，不接管推进，不产生新 Costmap。若采集失败，保留原目录，用明确的 `--through-tick` 截断到保护退出之前，仅分析有效前缀。

增量最后一帧与同样输入和门限下的批处理逐字段比较，另可按独立时间窗口回放核对。不同录包的姿态局部原点不共用，离线参考表面覆盖报告可以比集合，不据此把地图拼起来。

## 本机 B0 实时联跑

2026-12-09 的 B0 联跑同时启动 Stonefish 1.6、SVIn2 和 RTAB-Map，不使用录包输入。24.25 s 任务窗口内两路双目 243 对同戳都在地图端看到对应的 CameraInfo，约 10 Hz。RTAB-Map 发布 23 条处理信息，10 次占据图内容实际改变，约 0.41 Hz，低于 1 Hz 地图检查目标。录包仿真时钟和墙钟约 1∶1。处理中位约 29 ms（整次运行），定位一次短暂停止约 0.24 s 后恢复。地图更新源时刻全部有精确匹配的已准入 SVIn2 位姿。地图 TF 与仿真真值隔离。该工况尚无证据表明 GPU 算力是地图更新率的主要瓶颈。没有上云。

该 RTAB-Map 联跑用双目输入，声呐逐束点独立记录。自研三维轮廓是另一条回放展示支路。此结果不代表声呐已经融合进 RTAB-Map，也不代表运动中回环验收、Nav2 或避障完成。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source "$STAGE1_BRIDGE_BUILD_ROOT/bridge-install/local_setup.bash"
export LD_LIBRARY_PATH="$STAGE1_BRIDGE_BUILD_ROOT/core-install/lib:$LD_LIBRARY_PATH"
python3 stage3/run_b0_live_rtabmap.py --domain 232 --sequence 1
```

录包、原始观测、数据库、生成的媒体和本机 SDK 不随 Git 同步。运行前需备齐 Stage 1 1.6 control/description、Stage 2 源采样时钟桥和 SVIn2 估计器构建，以及 ROS 2 Humble 的 RTAB-Map/OctoMap。见 [B0 构建与两端版本约定](B0_LIVE_SETUP.md)。

### B0 地图更新率的同包诊断

原本机 B0 的任务窗口内，RTAB-Map 处理 23 帧，其中 13 帧标记为小位移并移除候选节点，恰好对应 13 次没有新占据图内容。三组回放只用同一原始双目、时钟和原戳 SVIn2，不回放已经算好的地图。配置与结果如下。

| 配置 | 实际改变内容的栅格 | 全任务地图更新 | 运动段地图更新 |
|---|---:|---:|---:|
| 默认 0.10 m / 1 Hz | 10 | 0.41 Hz | 0.53 Hz |
| 0.05 m / 1 Hz | 15 | 0.62 Hz | 0.86 Hz |
| 0.05 m / 2 Hz | 19 | 0.78 Hz | 1.06 Hz |

角度门槛、定位和控制配置不改，开头低速 3 s 均没有新增图。默认仍是 upstream 设置，两个变更仅作为命名的 B0 诊断配置。重复发布相同的栅格不计为内容更新，移动段定义是评测用的速度统计，不是新增门槛。尚未验证 T2、地图精度、回环或 Costmap。

```bash
source /opt/ros/humble/setup.bash
python3 stage3/run_b0_rtab_rate_replay.py \
  evidence/phase3/B0_svin2_live_rtabmap_01 evidence/phase3/B0_rtab_rate_candidate_NEW \
  --domain 225 --preset linear-half-2hz
```

如需在同机独立试验实时版，在上述联跑命令后增加 `--map-update-profile linear-half-2hz` 并给一个全新的试次号。回放和联跑使用同一套配置定义；不关闭运动门槛，不强制重复发布凑频率，不修改默认启动配置。

选开 5 cm / 2 Hz 后做了两次本机 B0 联跑。首次在控制端触发原有时钟保护，不计完成。重试完成，但有 8 次短暂停顿，更新实测全段 0.57 Hz、运动段 0.81 Hz。它没有在实时联跑重现同包回放的 1.06 Hz，也没有通过实时地图频率验收。因此暂不替换默认配置或据此决定云端算力。

### B0 定位反馈延迟诊断

联跑 `_03` 的 8 次暂停不是丢定位帧。任务中 263 对原始双目各有同戳的有效 SVIn2 位姿，以及网关准入的估计反馈。暂停发生时，上一条位姿已达 260–270 ms，超过 250 ms 门限。下一次 20 ms 网关检查收到有效新位姿，Pilot 仍按原有逻辑等两个不同采样时刻的新状态再恢复水平运动。`_02_failed` 是另一次异步停顿，录包端源时钟继续前进，但 Pilot 推进命令流和 SVIn2 输出都出现长间隙。目前不足以定位到具体线程或 DDS 行为。

启动器可选 `--trace-graphics`，保存窗口渲染统计和双目发布时间。`--display-hz` 只限制显示窗口的呈现频率，默认仍为 20 Hz，并不改变 10 Hz 双目或逐束声呐的传感器采样。诊断参数随每次运行写入 `config_snapshot/graphics_env.json`。

B0 本机三次对照固定 5 cm / 2 Hz 和光学、声学及控制配置，仅改变窗口呈现上限。20 Hz 两次均未暂停，1 Hz 一次有两次暂停。20 Hz 的实际地图更新在两次运行中分别为全任务 0.83 / 0.92 Hz、运动段 1.11 / 1.25 Hz。这表明该地图配置在短程能够实时工作，但不是整个任务已经达到 1 Hz 或定位偶发停顿已经解决。默认值不动。

```bash
python3 stage3/run_b0_live_rtabmap.py --domain 232 --sequence 7 \
  --map-update-profile linear-half-2hz --trace-graphics
python3 experiments/audits/audit_b0_feedback_timing.py evidence/phase3/B0_svin2_live_rtabmap_07
```

分析器使用录包端收到的 `/clock` 把采样戳对到墙钟，再按原戳比较双目、估计和反馈的到达时刻。结果是端到端到达延迟，不能当作单独 GPU 执行时间。未改估计器、看门狗和控制链路。未使用真值作为定位或建图输入。

### B0 箱角重访与 T2 声学覆盖

`--route crate-revisit` 选开约 40 秒的箱角重访路线，复用原有飞控、时钟与接触保护，不改变默认路线。使用全新的试次号。普通箱面实跑到达原结构附近，但没有通过有效回环。仅作为正对照，`--crate-texture-control` 在隔离的场景副本中给箱面加固定纹理，不改地形、碰撞、颗粒、相机或算法门槛。该对照在返回时形成了非相邻的空间近邻闭合约束，不等于纯外观全局重定位。

```bash
python3 stage3/run_b0_live_rtabmap.py --domain 232 --sequence 3 \
  --route crate-revisit --map-update-profile linear-half-2hz --trace-graphics
python3 experiments/audits/audit_b0_loop_closure.py evidence/phase3/B0_svin2_live_loop_03
```

T2 #19 录包用原速重放逐束声呐、IMU、水压和源时钟，不发布相机、真值或控制量。实测任务内 7 条声学水平相对位移，其中 2 个扫描窗没有通过门控的视觉更新。逐束去畸变能展示这些时窗里重叠的二维结构，但不是全局三维地图。压力仍是独立深度，T2 水平位姿不能输入要求完整姿态的三维建图。不可据此启用 Nav2 或把 T2 的结果外推到更重浑浊。

```bash
source /opt/ros/humble/setup.bash
capture=evidence/phase2/stage2-acceptance-20261208/T2_svin2_19
result=evidence/phase3/T2_svin2_acoustic_replay_NEW
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=225 python3 stage2/run_ping360_frontend.py \
  "$capture" "$result" --sector -32 16 --condition-on-sim-rotation
python3 evidence/phase2/stage2-t2-repair-20261209/score_acoustic_coverage.py \
  "$capture" "$result/coverage.json" "$result"
```

后一命令是独立评测，才读取仿真真值参照。运动记录与诊断材料留存在本机，以上步骤不依赖云端 GPU。

### T2 带重复观测标签的二维实测轮廓

```bash
source /opt/ros/humble/setup.bash
python3 stage3/t2_planar_sonar_map.py \
  evidence/phase2/stage2-acceptance-20261208/T2_svin2_19 \
  evidence/phase3/T2_svin2_acoustic_replay_01 \
  evidence/phase3/T2_svin2_planar_map_NEW
```

按已通过质量检查的声学包恢复逐束去畸变几何，只用原戳水平 `x/y/yaw` 和同一有效回馈分段的两锚点定位置。T2 为 8 Hz 双目，最多接受 140 ms 括窗，不跨失效、不外推。更晚但无法准入的整对扫描保存在单独的局部视图。没有使用真值或读取水压来造高度，也不输出空闲区（本段同样针对旧 MSIS 单波束；当前 128 束 native FLS 的 3D 束向包含高度）。

`measured_xy.csv` 中 `supporting_packets` 是同段互为最近点且局部法向相容的**不重叠声学包**数，包含该点自己的包。同一包的两次扫过不算两张独立票。默认 15 cm，在 `--repeat-distance-m .10` 的同源对照中仍得到几乎相同的重复结构。点位的 `pose_only_sigma_m` 只传播锚点水平位姿的协方差，不含声学拟合的不确定性，也不是绝对精度或占据概率。源 SVIn2 已用了声学约束，留出的角度格只检验局部拟合外的重复观测，不能把结果当作独立定位测量。空白保持未知，地图继续离线审查，不接 Nav2。

### T2 定艏往返试验（未通过）

`run_t2_revisit.py` 延用 T2 #19 的水流、相机、逐束声呐和水平融合档位，换用隔离的 33 秒低速往返参考。以配置快照中的哈希区分旧 #19 与当前安装的估计器，不当同二进制。飞控仍只使用有时效的估计，不接真值。可以在录包结束后用 `audit_t2_revisit.py` 看实际物理轨迹、估计轨迹与指令三者，真值只读取到此评测工具。

两次均在既有保护下停止，一次是反馈过期后未取得连续新状态，一次是实际位置漂移导致接触主柱。后一试次的声呐在 14.49 秒后未再发出合格水平约束，隔离复放复现该空窗。早期 5 条声学约束还有 3 条在原生端因缺少有效历史状态括窗未能融合。暂停运动试次，不用已知场景或真值接管，不放松传感器判定与既有保护。先分开验证声呐几何可观性和延迟约束的状态保留时窗，再复测回访。

### T2 延迟约束与近距回波对照

对碰柱录包用 `run_t2_window_replay.py` 以原速回放双目、IMU、原戳压深、原录包里的声学约束和源时钟。未启动 Stonefish、反馈网关或控制环，两组只改 `numImuFrames`。20 帧融入 2/5 条任务约束，24 帧融入 5/5 条，采样到估计到达的 P95 从 125.67 增至 130.55 ms。保留原默认 20，`run_t2_revisit.py --history-frames 24` 只是待实跑的显式候选，未验收运行时反馈。

`t2_sonar_approach_shadow.py` 从原始回波独立试验前方接近否决。在碰柱录包中比接触早 12.7 s 得到近距条件，参考 T2 #19 没触发。它只输出诊断，不发控制指令，缺回波不意味安全，2 m 只用于当前模拟对照。原始回波最后的主柱可见性和位姿使用真值事后核对，没有把真值送给该工具。下一步在安全距离先收集斜向或横移的新扫段，保持两个方向的几何观测，再做闭环。

工程参考采用 [固定延迟平滑](https://borglab.github.io/gtsam/fixedlagsmootherexample/) 的历史状态覆盖原则和 [真实港池及岸边的机械声呐配准](https://onlinelibrary.wiley.com/doi/full/10.1002/rob.22272) 的多扫段局部图方法。后者使用 DVL/IMU 估计逐束运动，本项目只借鉴匹配结构与可观测性检查，未宣称复现其传感器组合。

### T2 全扇区近距保护与横扫采样（未验收）

`run_t2_lateral_capture.py` 是隔离的本机仿真入口。原地把初始艏向改成 +17° 以把主柱和侧柱放进现有扇区，固深和定艏，只给 +0.35 m 横移及返回 +0.05 m。T2 东流、浑浊度、原始扫描、保护门限不变，显式使用 24 帧候选。近距规则观察全部 −32…16 原生格，扇区以外或无回波不代表安全。触发后立刻撤去推力，观察最多 3 秒，碰撞、时钟或束失联仍会提前停止。它不保证水流下刹停。

```bash
python3 stage3/run_t2_lateral_capture.py --domain 232 --sequence NEW
python3 experiments/audits/audit_t2_lateral_capture.py CAPTURE_DIR NEW_EVAL_DIR
```

仅为模拟正对照，可用 `--standoff-m 3.4 --proof-at-task-s 7.5` 在运动中提高触发距离，原 2 m 保护在此前一直启用。第 01 趟两结构覆盖 8/9 个完整扫程且两条任务约束都入图，但主柱随漂移出扇区，约 +13.84 s 越过估计走廊后终止。第 02 趟未满足启动连续有效状态，未释放支撑、未触发近距否决，因此没有实际滑移结果。离线几何审计才读取仿真真值，不用于估计或控制。仍未通过 T2 完整横扫和闭环验收。

### T2 固定支撑与撤推诊断

```bash
python3 stage3/run_t2_held_probe.py --domain 232 --sequence NEW
python3 stage3/run_t2_held_probe.py --domain 232 --sequence NEXT --native-cpus 0-11
```

两个命令只供本机仿真。沿用 T2 横扫的传感器与 24 帧候选，施加原场景来流，按原 Pilot 的位姿、压力、时钟和连续有效时间判定起航资格，但一直保留物理支撑、不发送推进命令。第二个只在本机把原生 SVIn2 限制到性能核，编号不可移植。四次均具备起航资格，后续仍有间歇过期。绑核只做选项，不改默认，也未证明可代替估计计算优化。

另外一趟实时提前否决正对照，在任务 +5 s 后提高阈值为 3.4 m，触发后 3.02 s 内录得 151 条零水平推力指令。ROV 仍东移约 0.53 m，尾段速度约 0.25 m/s，无接触。结果是特定 T2 侧流下的有限时间撤推位移，不是刹停距离或生产阈值。没有扩大地图或完成回访，未接 Nav2。

### T2 #07 同包回放的误差与延迟复核（离线）

`audit_t2_replay_ned.py` 只用于比较同一录包的原生 OKVIS 位姿。先把 Z-up 父坐标转成 NED 轴向，再只用首个共同采样点对齐平移和航向。不要拿它重复转换反馈桥已输出的 NED 位姿。四趟按 307 个共同采样点重算，基线水平 RMS 为 4.24、4.77 m，视觉重投影修正候选为 7.14、5.45 m。旧的未转换评分不再使用。候选不能替换现有定位反馈。

`build_t2_latency_probe.py` 只在隔离副本中构建延迟探针。两次完整计算的到达延迟 P95 为 189、288 ms，仅在诊断中跳过协方差计算时为 133 ms。跳过时质量状态无效，不得用于控制。两次带探针的完整回放在任务声呐到来前已有早期视觉异常，另外末尾约 17 s 没有新的声学位移约束。启动异常的具体触发条件仍未确定，两项结果也不构成实时联跑或定位精度验收。

### T2 双目启动修复候选（未替换在线版）

`build_t2_startup_probe.py` 仅在候选副本中替换前端编译单元。固定 RANSAC 随机种子后，`run_t2_startup_prefix.py` 在相同左右目匹配表上，五次复现旧代码把右目旋转模型误用成完整位姿模型。启用相机模型隔离后，三次仅写入验证通过的左目完整位姿。短回放沿用模拟支撑启动，不是动态下水试验。

固定种子的同包整段对照只切换相机模型隔离开关。307 个共同源戳的 NED 水平 RMS 为 4.43 → 4.27 m，历史基线 #02 为 4.24 m。两臂都接收 12 条声学量测包、挂接 7 条任务约束，最后约 17 s 仍无新约束。候选修复的是启动逻辑，整段定位没有优于基线，不能替换反馈或用于整段拼图。原录包仅覆盖 −32 至 +16 格，测试更偏方向须新采。

### T2 原戳声呐惯性水平修正（诊断候选）

原生 SVIn2 仅提供已收到的姿态。水平估计独立使用原始 IMU 和已完成、互不重叠的声呐相对位移，修正未来的积分速度，不改写历史位姿。运行入口为 `replay_t2_causal_xy.py`（录包收包顺序）和 `run_t2_causal_xy_ros.py`（原速 ROS 2 消息到达顺序）。真值只在回放结束后由 `score_t2_causal_xy_ros.py` 评测。原生运行和控制权保持不变。

T2 #07 原速 DDS 对照两次，水平 RMS 由 4.265 ± 0.026 m 降到 0.503 ± 0.014 m。两次共同比较的声呐新鲜区段为 744/1917 个输出，RMS 由 2.197 ± 0.003 m 降到 0.339 ± 0.004 m。留出的 #19 独立录包按原收包顺序单次重放为 1.425 → 0.486 m。#07 仍有 13.45 s 尾段不能判定有效，不能用整段分数替代有效覆盖指标。只验证有物理支撑的启动，不接控制、全程拼图或三维规划。

### T2 分段转扫与搜索速度边界（独立传感器夹具）

`run_t2_sector_capture.py --staged` 在 Stonefish 用同一段预设运动采集原扇区和分段转扫的逐束回波。无控制、无真值估计输入。用 `score_t2_sector_capture.py` 维持既有 5 s 去畸变和几何留出检验，显式的 `--fixture-speed-envelope` 只在离线对照中按 0.30+0.18 m/s 改变搜索上限，不改实时配置。

两次新采的 #04/#05 原扇区任务内可用位移约束为 3/4 条，分段转扫加物理搜索范围为 6/8 条，末次可用约束至任务末尾为 24.25/21.74 → 5.45/5.55 s。中途最长更新间隔仍为 14.10/9.10 s，分段时间是夹具条件，不代表自主转扫验收。任务结束后才算出来的量测不计入以上数据。

### T2 中段声呐空档对照

同包在原种子失败后增加一条由先前量测和 IMU 转换的初值，#04/#05 各无新增量测。具体的非收敛来自匹配在多个对应集合之间振荡。仅在离线评分器打开 `--oscillation-retry` 时，缩小反向迭代步长，保持原始步长收敛检查、双向秩、留出检验和去重。#05 的最长任务内更新间隔从 9.10 s 降至 7.20 s，#04 仍因一个方向约束不足被拒。

新采的 #06 只在传感器夹具使用 `--extend-first-staged-dwell`，把切换从 +22.20 延至 +22.65 s。真实扫束补出一条 +22.59 s 可用的量测，但单独改切换仍有 12.11 s 最长空档。对 #06 同一录包开启上述求解退路后降到 8.99 s。两项都只作隔离验证，没替换在线反馈，也不把仅单方向可观测的数据输出为完整 XY。

### T2 弱方向与折返点复测

`score_t2_sector_capture.py --audit-velocity-modes` 记录原配准选中线性化的强弱方向，不改任何准入决策。#04 中段最弱轴为机体前向偏右约 15°，侧柱的对应回波距离折返点太近，测量时间差不足，导致时间加权后第二个方向比仅 0.188（原门槛 0.22）。

原位夹具使用 `--extend-middle-upper-bound` 仅将中段上折返点从 −20 格改到 −12 格。相同阶段、同一原始航迹的两次新采，均补回一条中段量测，任务内约束 7→8 条，最长无更新间隔 14.00→7.60/9.80 s，末端 1.75 s 不变。两次通过的不是同一对扫段。独立的 `--viewpoint-offset-ne-m -0.4 0.8` 也补回一个中段扫段，但总数未增加且末端空档变长。不替换在线设置，不接飞控或全程拼图。

### T2 单声呐提速及实测短扫段（独立传感器夹具）

`run_t2_sector_capture.py` 增加显式短量程、单头和节拍试验开关。原航迹下使用 0.75–8.5 m、202 个距离格、0.9° 角步进，两次 Stonefish 源戳测得每秒 51.05/50.45 束，非整幅帧率。`t2_acoustic_subsweep.py --rolling` 只用已到达的连续实测角度，不补束、不重复使用同一段回波，保留既有去畸变及几何门槛。

相对之前两次 7.60/9.80 s，提速试验的最长新约束空档为 3.81/4.90 s，38.34 s 任务内声学支持新鲜率为 75.64%/69.46%。同一短量程录包若仅用完整扫段，空档为 6.10/4.80 s，因此短扫段并非每次都单独改善。只用从静止启动的原始 IMU 和声呐约束独立估计，整段水平 RMS 为 2.163/0.676 m，不满足稳定定位验收。该 RMS 只在离线对照中使用真值，同包关闭评分后轨迹逐字节一致。无飞控闭环、无原生 SVIn2 修改，实物可达速率未验证。

夹具的陀螺角速度只有零均值白噪声。在 `replay_t2_fixture_inertial.py --white-gyro-fixture` 对照中，不再把启动段有限样本的均值当作固定零偏减掉，其他输入和门槛完全不变。两次短量程高节拍回放的水平 RMS 变为 0.352/0.316 m。该开关核对录包场景的噪声合同，不是实物 IMU 零偏模型，也不能替代动态初始化或闭环验收。

### T2 启动扫束归属与晚段转扫

`score_t2_sector_capture.py --task-only-support` 在记扫束已用之前核对锚点是否能交给任务观察器。参考锚点一定在任务内，实际支持扫束可以早于任务起点。不因无法入任务窗口的配准而占用后来可用的扫束。`t2_acoustic_subsweep.py --rolling --whole-task` 以同样约束验证各时段连续前缀，默认仍是原中段试验，控制和在线前端不改。

原短量程高节拍两包的首次声学就绪从 5.70/5.89 s 提前至 4.39/4.49 s，38.34 s 内新鲜率变为 79.16%/75.95%。候选仍需两个不重叠的可信约束。第一包启动后的最长失效段从 0.94 增至 2.11 s，因此不能用启动改善代替全程新鲜验证。

另用 `run_t2_sector_capture.py --extend-late-upper-bound` 新采两包，把 +29 s 后扇区从 [−120, −56] 改为 [−120, −48] 原生格，下界保留。首个完整晚段扫腿的侧柱实测深度核对回波为 13/13 束（原 4/5），首次可信晚段约束均在 +31.59 s（同模式原 +31.30/+32.89 s）。晚段最长声学失效为 0.91/0.89 s（同模式原 0.70/2.14 s）。整段水平 RMS 为 0.489/0.609 m，未优于保留原扇区的 0.365/0.322 m，且两组在 +29 s 前已有误差差异。新角度只用于夹具验证，不替换默认。

### T2 迟到相对量测修正当前位置（离线地图候选）

`replay_t2_causal_xy.py --delayed-map-xy` 和夹具同名开关用 4.5 s 有界相关位置副本承接原声呐两个历史锚点，延续原判定的扫束独立性和数据到达顺序。`max_pair_interval + max_packet_age` 决定保留时长，没有增加接收门限。过去发布的记录不回写，当前位置仅在地图诊断支路调整。原在线连续估计器及 TF 无改动。

原源时钟及相同七条声学约束条件下，T2 #07/#19 同包整段水平 RMS 为 0.489→0.218 m 和 0.486→0.150 m，声学新鲜部分为 0.281→0.045 m 和 0.484→0.077 m。两包候选连续采样间最大位置变化为 0.149/0.521 m，不可接控制或声称是连续 odom。#07 仍有 13.45 s 无新鲜声学支持，诊断不能代替三维定位、闭环或全程建图验收。关闭评分时输出轨迹与开启真值离线评分逐字节一致。

### B0 估计地图到 Nav2（仅显示规划）

`run_b0_costmap_replay.py` 在独立本机 ROS 域回放估计产生的 OctoMap 投影、专用 TF 和原时钟，通过原生 Nav2 Costmap 与 `ComputePathToPose` 核对规划接口。只播放白名单，不起控制器，不发布推力、真值或速度指令。未知格继续不可走。

同一 B0 原始双目和估计录包，在原地图参数上仅启用 `Grid/RayTracing` 后，任务末图的已观测自由格为 19→1538，最大四连通自由区为 6→1397。经 Costmap 膨胀后仍有 702 格的最大连通区域。原固定起终点查询因为起点未知、目标处于安全膨胀区，输出 STOP。0.907 Hz 是隔离回放中 24.25 s 内 22 次不同内容更新，不是在线端到端或 Jetson 的频率验收。

在该 Costmap 已观测的内部选取一对通用显示测试点。直连不通，原生 NavFn 能返回路径，但独立逐格核对发现经过未知格，保留 STOP。同一张 Costmap 和同一坐标改用原生 SmacPlanner2D，未知仍禁止，保持原通胀和圆形半径，禁用路径平滑，输出 51 个点的 6.16 m 路线且独立核验通过。结果只作静态显示，不替代原任务起终点，也不算动态绕障或控制测试。

### B0 长航迹彩色点云对照

用独立 B0 多视角录包 `B0_svin2_multiview_survey_02` 的原始双目、原戳估计位姿和时钟进行原速回放。`--multiview-survey` 仅显式放行这个录包。回放不播放真值、声呐或控制。使用该数据库的已存优化位姿对比不限光轴深度、5 m、4 m 及 4 m 加 SOR（24 邻点、1σ），不改建图或规划默认值。

```bash
python3 stage3/run_b0_rtab_rate_replay.py \
  evidence/phase3/B0_svin2_multiview_survey_02 evidence/phase3/B0_rtab_long_multiview_NEW \
  --domain 219 --preset linear-half-2hz --octomap-raytrace --octomap-3d --multiview-survey
python3 tools/export/export_b0_colored_variants.py \
  evidence/phase3/B0_rtab_long_multiview_NEW/rtabmap.db evidence/phase3/B0_rtab_long_rgb_variants_NEW
```

长航迹生成 61 个已存关键帧，短航迹为 29 个。4 m 下，长航迹补到了箱体的匹配表面，侧柱只有在 5 m 或不截断的导出里匹配到。SOR 从长航迹的 4 m 导出移除 5,396 个点，但也降低了主柱参考表面片的有效覆盖。距离截断和 SOR 仅作用于展示点云，未使未知空间成为已验证的可通行空间。离线结构评测可用 `tools/score/score_b0_rtab_exports.py`，用首个匹配真值位姿确定世界坐标对齐，不进行 ICP，不把真值反馈给建图。

### B0 跨视角量测与三维自由空间影子验证

```bash
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 stage3/run_b0_guarded_stereo_rays.py \
  evidence/phase3/B0_svin2_multiview_survey_02 evidence/phase3/B0_guarded_rays_long_NEW
```

使用同包 5 m 光轴范围内、通过双目左右一致性与纹理检查的量测。比较原始射线、多视角确认并按深度缩短自由前缀、增加已有占据冲突否决与独立自由票、只写占据。确认只读取原始时刻以前的两个相互分离的视角。一条射线与先前估计占据的保护区冲突时不写自由。未知体素仍未知，占据优先。真值只在影子体积已经保存之后用于评分。不修改 RTAB-Map、飞控、Nav2 或 OctoMap 生产链，不代表传感器回放的真实运行速度。

三包独立 B0 录制（47 / 119 / 81 采样双目视角）内，末版守门均没有把参考两柱和箱体内部的体素中心标成自由，但在 0.55 m 条件下也都没有合格自由体素。该方法现阶段只适合作为影子评估。若要证明三维绕管，需围绕候选路径增加有重叠的不同深度和角度观测，并在走管上方或下方之前确认整段体积，不以缩小净空或跳过未知换取出路。现有冲突规则只否决新射线，不追溯清除后到障碍背后的全部旧自由票。

### B0 侧柱近距补扫与逐点视差展示候选

固定 12 cm 相机平移门槛会丢掉一部分对远侧柱有横向视差的有效观测。默认双目筛查不变。仅离线显式选开 `--dense-keyframes --compare-ray-parallax` 可在相互有时间和横向基线的两个见证视角都通过原深度及往返回投条件时恢复额外点。额外点仅追加到没有严格点的 6 cm 体素，不更新严格版 XYZ、RGB 或三角面，也不产生自由空间。近距补扫可用 `--max-depth-m 4` 作为限制远点的独立展示对照。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source "$STAGE1_BRIDGE_BUILD_ROOT/bridge-install/local_setup.bash"
export LD_LIBRARY_PATH="$STAGE1_BRIDGE_BUILD_ROOT/core-install/lib:$LD_LIBRARY_PATH"
python3 stage3/run_b0_multiview_survey.py --side-pillars --domain 232 --sequence NEW_NUMBER
python3 stage3/reconstruct_stereo_surface.py \
  evidence/phase3/B0_svin2_side_pillar_survey_EXISTING \
  evidence/phase3/B0_side_pillar_reconstruction_NEW \
  --dense-keyframes --compare-ray-parallax --max-depth-m 4
```

实际补扫完成一次。共同比较的 352 个侧柱参考片中，原长包稠密采样加逐点视差支持 53 个，单独近距补扫用相同算法、不截到 4 m 时支持 220 个，4 m 仅展示版本支持 176 个。后者更易辨认，但侧柱邻域表面距离 P95 仍约 0.60 m。该结果不是全场地图或路径验收。

### B0 近距补扫点云展示去噪

```bash
python3 stage3/filter_stereo_display_cloud.py \
  evidence/phase3/B0_ray_parallax_targeted_02/reconstruction/stereo_surface_ray_parallax.npz \
  evidence/phase3/B0_surface_display_targeted_NEW
```

输入是 6 cm 合并的局部彩色点云，不是 RTAB-Map 原生体素。可选输出 `radius_control.npz` 与 `protected_surface.npz`。后者在半径邻域筛选之外保留原互证面片周边的测量点，不移动、不补点、只保留原有未受影响的三角面。用于同一 7 m 的近距柱体展示，不替换原始量测或生成可通行地图。在稀疏远距柱面上有明显损失，因此不全局启用。

### B0 量测守门到原生 OctoMap 与定深规划旁路

可选的 `--orientation-gate` 在双目生成深度时排除局部梯度方向分散的候选，保留现有左右一致性、纹理、多视角和占据冲突检查。`--voxel-end-reserve` 只在通过原冲突检查后缩短自由前缀，不恢复已拒绝的命中。两项默认关闭。`--native-octomap` 以原戳在 `stage3_odom` 写出并读回验证 ColorOcTree，只写明确空闲或占据的体素，不给未知格填值，也不重新投射自由射线。

```bash
source /opt/ros/humble/setup.bash
python3 stage3/run_b0_guarded_stereo_rays.py \
  evidence/phase3/B0_svin2_side_pillar_survey_01 evidence/phase3/B0_guarded_native_NEW \
  --orientation-gate --voxel-end-reserve --native-octomap
python3 stage3/project_guarded_native_b0.py \
  evidence/phase3/B0_guarded_native_NEW/native_octomap \
  evidence/phase3/B0_svin2_side_pillar_survey_01 evidence/phase3/B0_guarded_projection_NEW \
  --depth-m 2.5 --half-width-m 0.55
python3 stage3/run_b0_costmap_replay.py \
  evidence/phase3/B0_guarded_projection_NEW evidence/phase3/B0_guarded_nav2_NEW \
  --domain 216 --guarded-shadow --start 0 0 --goal 3.65 -2.55 --planner smac2d
```

建树及解码需已准备好的 Humble OctoMap 运行时和 C++ 编译器，Nav2 回放另需原生 `planner_server` 和 SmacPlanner2D。固定深度投影中，一列有任何占据就记作占据，整列均明确空闲才记作空闲。未探到的区域仍未知。旁路仅供 B0 静态地图接口及拒绝行为验证，不切换实时建图输入，不给控制器发送路径，也不证明三维上绕或下绕已通过。

### B0 在线动态加障

源时钟桥接按上面的 B0 实时联跑准备。仅开启阶段一已有的动画障碍物并改轨迹，RTAB-Map 原生地图直接进 Nav2。两次用相同固定起终点请求路径。真值仅录包后审计障碍是否确实进场，不参与地图或规划。

```bash
python3 stage3/run_b0_dynamic_trial.py --sequence NEW_NUMBER --domain 213 --goal-x 1.60
python3 experiments/audits/audit_b0_dynamic_trial.py evidence/phase3/B0_svin2_live_dynamic_EXISTING
```

预设 pilot 负责采集，规划器无推进权限。`dynamic_audit.json` 分开记录实际地图变化、两次原生 action 和旧路线在后图上的逐段复核。若前后都 STOP，不能算旧路线取消成功。`--goal-x` 只改变显示请求，不改变 pilot 或地图。`--quarter-cell` 用于同场景另一次试验，复测 NX 候选的 0.025 m 线运动门能否使在线更新率超过下限，不作为默认配置。

### B0 隔离横管、多深度原生占据验证

本工况只作额外三维验证，不计入原 B0 基线的独立重复。将原有圆柱管转到横跨水路，保留管径、长度和材料。先观测管上方，再按独立脚本潜到下面采集。只对通过既有 SVIn2 位姿准入与多视角守门的量测建树。

```bash
python3 stage3/run_b0_multiview_survey.py --cross-pipe --sequence NEW_NUMBER --domain 212
python3 stage3/run_b0_guarded_stereo_rays.py \
  evidence/phase3/B0_svin2_cross_pipe_survey_EXISTING evidence/phase3/B0_guarded_cross_pipe_NEW \
  --orientation-gate --voxel-end-reserve --native-octomap
python3 experiments/audits/audit_b0_pipe_native.py \
  evidence/phase3/B0_guarded_cross_pipe_NEW/native_octomap evidence/phase3/B0_cross_pipe_route_NEW
```

三维审计直接读原生树，不使用场景几何填充未知区域，也不把采集时编好的路径当规划输出。同深、上下自由搜索、管下同深三个查询固定 0.55 m 净空，各自记录能否通过。没有合格路径时输出 STOP。仅排查归档中止录包时，可显式加 `--diagnostic-terminated-pipe`，只取故障时刻之前的数据，不得用作完成的实验或地图放行。

可用 `--cross-pipe --pipe-early` 选择 44 s 的补采路线，先下潜再扫左右，绕过原长路线在 45 s 之后不能恢复跟踪的限制。可另传 `--pipe-full-qr-build evidence/phase3/T2_svin2_full_target_qr_build_01/summary.json`，仅此隔离采集验证使用哈希固定的六轴目标 QR 候选。接触、走廊和时效保护不变，尾段仍不施加推力。净空审计另外记录「只把未知当作阻塞」的覆盖上限，该上限仅做归因，不可供规划。

两条补拍诊断路线 `--pipe-revisit` 和 `--pipe-oblique` 与 `--pipe-early` 互斥。它们保留原仿真起点和查询坐标，另外使用上游观测站，分别从管后回看和斜看。斜视路线的远侧区域只有在已过管且仍在原下潜深度约束内才启用。守门回放会记录固定查询点的中心像素是否入镜、是否有合格深度及是否得到缩短射线支持，该诊断不写自由体素。已知 #06 和 #07 在既有 45 s 恢复边界后因同类位姿过期中止，当前仅有失败前缀诊断，不算新正例。

`--pipe-stations` 用 42 s 在管前后退并分深度驻留，借现有主柱作背景。`--pipe-floor-look` 是另一个 42 s 诊断，使用中层驻留和下俯 18° 的隔离双目向海床取证，同步更新录制快照中 SVIn2 的两眼外参。两者都不穿管，不改变默认相机、净空门或时效门，也不把脚本动作当规划结果。先用 `audit_b0_pipe_goal_feasibility.py` 对采集快照的 `world.scn` 检查理想几何对照。原浅层目标保留不变，`audit_b0_pipe_native.py --station-goal` 另查预先声明的右移浅层目标。只有估计地图自身的自由体素可以进入该查询，解析几何只用于独立对照。

`python3 experiments/audits/audit_b0_pipe_ideal_depth.py EXISTING_COMPLETE_SURVEY NEW_EVIDENCE_DIR` 建立同录包深度对照。模拟几何的第一交点按原戳真实相机位姿生成，再按相同的准入估计位姿、像素采样、守门与规划净空放入独立诊断图。真实双目和理想左眼各产一张单次射线图和一张守门图，另对实际采样像素核查双眼第一交点。理想左眼能通过不代表双目或真实闭环通过，未命中保持未知，理想深度不发布任何话题也不送正式建图。

功能湾是独立的正例验证，在同一横管后放置一个相机可直接观测的固定纹理实体。`--pipe-functional-bay --pipe-bay-floor-look --pipe-bay-live-map` 使用双目、估计里程计及实时 RTAB-Map 原生树，额外记录 `/stage3/map/octomap_full`。它不依赖渲染深度或已知地图。两份原速估计图独立筛出的功能湾起终点固定为本地 NED `(0.85,-0.15,3.25)`、`(2.40,1.10,3.25)`，由实录同戳 `map→odom` 转到规划图，不能直接混用坐标。正例要求定深 STOP、三维可通过 0.55 m 且判断所有路线段，再离线对照实际管体。功能湾结果不替代原 B0 场地、浑浊工况和实机验收。

加入 `--pipe-bay-live-query` 时，独立只读探针在任务末段按实际地图源戳、合格估计与 `map→odom` 校验后在线计算同深及三维查询，结果保存到 `live_3d_queries.jsonl`，不发布控制。复核此文件的原生负载摘要与同趟 ROS 录包中的原生地图必须一致。

`pilot_epoch_interlock.guard_pilot` 是隔离回归用的可选包装器。确认局部坐标 epoch 变化后清除旧锚并发零，必须用新任务在新坐标重新锁存。它不改变默认 pilot 或实际飞控/EKF3 行为。

`--cross-pipe --pipe-timing` 复用提前下潜参考的前 25 秒，不经过管轴。可在保持 RGBA、传感器频率和 20 Hz 观察窗口设置不变时，用 `--pipe-stereo-readback async|sync` 分别录制单变量读回对照，再用 `audit_b0_feedback_timing.py` 按原戳拆解双目、原生估计与路由到达延迟。录包统计用于跨进程时延分析，不是 GPU 内部计时。短跑的同步读回尾延迟更差，默认不变。可用 `run_b0_native_timing_replay.py` 回放固定录包，仅用隔离原生探针做内部计时，且不启动 pilot 或回放真值。

边缘化细分用 `build_b0_marginal_latency_probe.py` 生成隔离探针，回放同时传入 `--trace-flag STAGE2_B0_PIPE_LATENCY_TRACE` 和 `--trace-flag STAGE2_B0_MARGINAL_LATENCY_TRACE`，用 `audit_b0_marginal_latency.py` 按量测源戳连接两类日志。对照回放另加 `--record-state`，用 `audit_b0_native_equivalence.py` 在相同原戳上比较时间、状态和质量。快速删除只可在 `build_b0_marginal_fast_removal_candidate.py` 的隔离二进制上通过 `--experiment-flag STAGE2_B0_MARGINAL_FAST_REMOVAL` 启用，复跑原设置衡量回放波动。局部耗时改善不算实时场景通过，也不改变当前源时效或净空要求。

### 舱内预算子链路

`stage3/config/` 保留 Nano、NX 候选和 NX 四分格诊断配置。`stage3/run_b0_capped_docker.sh` 在真正的 cgroup CPU 和内存硬限额内复跑估计 B0 的原生建图和规划。重复发布不计地图更新率。容器不是 ARM/Jetson 实机基准。未完成同任务 T2 前不能将候选档位作为生产定版。

### T2 #19 FS2D 同包诊断（不启用）

`run_t2_fs2d_replay.py` 用原戳声呐峰值和原始 IMU 将双扫投到同一水平朝向，再用上游 FS2D 的第一候选给原恒速拟合提供单个 XY 初值。保留原范围、局部几何和角度留出检查。真值只在落盘后计算相对误差与做缺失段评分探针，没有用于找配准解。原前端不变。

构建和输入约定见 `fs2d_upstream_runner.md`。同一 T2 录包中，只复现已有 7 条约束，没有补回遗漏的 19→20，单墙三对的原始零位移候选均被几何门拒绝。结果不用于三维入图或规划。

### T2 六轴到三维规划联调

使用同一个隔离的六轴目标 QR 构建，正常原速回放 T2。源消息白名单只放行时钟、传感器和冻结的声呐相对量测，不回放原录包中的旧位姿、真值、TF 或控制话题。新 SVIn2 通过正式的 Stage 2 时效和同戳协方差合同后，才进入 RTAB-Map 与原生 ColorOcTree。逐束声呐作为独立观测输出，不把二维声呐给成三维自由空间。地图和规划离线验证不替代精度验收。

```bash
python3 stage3/run_t2_mapping_bringup.py \
  evidence/phase2/stage2-acceptance-20261208/T2_svin2_19 \
  evidence/phase3/T2_svin2_full_qr_mapping_bringup_NEW \
  evidence/phase3/T2_svin2_full_target_qr_build_01/summary.json --domain 220

# 使用明确的 stage3_map 坐标（X/Y/Z，Z 向上）查询实际估计地图
python3 stage3/run_native_3d_plan.py evidence/phase3/T2_native_3d_plan_NEW \
  --derived evidence/phase3/T2_svin2_full_qr_mapping_bringup_NEW/derived \
  --start-map START_X START_Y START_Z --goal-map GOAL_X GOAL_Y GOAL_Z

# 单独证明解析原生体素与管下绕行，标记为合成场景
python3 stage3/run_native_3d_plan.py evidence/phase3/native_pipe_planning_bringup_NEW --fixture
```

未知区域、整艇 0.55 m 净空和逐段碰撞检查均保持原口径。当前实测 T2 图能进入规划器，但原任务起终点没有可认证净空，返回 STOP。合成管道正例不能替代传感器地图上的正例。两个入口均不发布推进命令。

### T2 短扫对过去局部子图（离线候选）

`run_t2_acoustic_submap_replay.py` 从已经接纳且完全早于当前波束的扫对生成固定局部子图。短扫在原逐束时刻共同拟合水平速度，保留原转动、性态、几何与留出约束。输出先落盘，随后才能读取真值做相对位移评分。

```bash
source scripts/env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 stage3/run_t2_acoustic_submap_replay.py \
  evidence/phase3/T2_svin2_acoustic_submap_ab_NEW
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 stage3/run_t2_acoustic_submap_replay.py \
  evidence/phase3/T2_svin2_acoustic_submap_holdout_18_NEW --holdout-18
```

#19 恢复局部 19→20，但它与 20→21 共用原始波束，不能并列发布为独立因子。#18 独立录包没有新增通过。保留原前端，不启用在线子图回退。

## 4090D 原生 720p T2 声学复验

`run_t2_sector_capture.py --native-720p` 可在已验证的 offscreen 核心录制双目与内参、声呐逐束、IMU、Bar30 和源时钟。新采只用已核对 T2 水型及流场的隔离场景和程序运动夹具。它不修改 `stage1/config/T2.yaml`，不验证自由艇抗流。用 `score_t2_sector_capture.py --causal-warm-start --oscillation-retry --task-only-support` 复现冻结 0.35 m/s 基线。同一录包另开结果目录，只加 `--fixture-speed-envelope` 以使用该运动夹具先前验证的 0.48 m/s 搜索范围。保持其余质量与新鲜度门限不变。两臂再用 `replay_t2_fixture_inertial.py --evaluate-truth --white-gyro-fixture` 独立重放。#01/#04 的同包复核恢复了晚段声呐约束，仍未解决中段空档与整段轨迹精度；此开关不属于在线配置。[配置差异与同包证据](../evidence/phase3/t2-fixture-speed-profile-20261210/README.md)。原始包放云机数据盘，不占根分区。

云端两次各录 383 对原生双目，时钟实测 1×。在冻结的 0.35 m/s 设置下，扩大末段扇区没能恢复约束。修正离线搜索上限后，原扇区和扩角扇区分别恢复 3 条和 2 条，暂无换扇区的证据。中段空档仍需改善几何观测，不使用放宽配准门填补。 [新采与逐束证据](../evidence/phase4/4090d_latency_t2_720p_20261210/README.md)
