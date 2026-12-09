# 阶段 2 步骤 2-0 仿真采样时钟

先完成四路源采样戳和唯一仿真 `/clock`，按本页重录 B0。旧 B0 未包含这套采样时钟，只用于接口冒烟，不改写其消息头充当正式回放输入。

## 当前主线

按服务器原稿《stonfish仿真验证SVln2》§4.3–4.5 做阶段 2。先补齐 2-1/2-2 的四路统一回放、逐束补偿、估计稳定性证据，再落实 2-3 时间对齐与 2-4 正式输出和反馈切换，最后做 2-5 的 B0/T2 同任务 `truth` / `svin2` 对照。当前的声呐重获、推力恢复与水平纠偏是实验或真值对照证据，不能替代上述任何未验收项。阶段 3 才做点云、RTAB-Map、地图回环和规划；阶段 4 才验收松杆、锁点与抗扰。后两阶段不作为本阶段推进条件。

## 独立构建

```bash
bash stage2/build_sample_clock.sh
```

构建从本仓库已验证的 Stage 1 Stonefish 1.6 core 和 bridge 源目录复制到 `.local/stage2-sample-clock`，应用[独立补丁](patches/stonefish-1.6-sample-clock.patch)。不替换 Stage 1 的库。只有显式设置 `STAGE2_SAMPLE_CLOCK=1` 时启用新时间语义。可用 `STAGE2_STAGE1_BUILD_ROOT` 和 `STAGE2_SAMPLE_CLOCK_BUILD_ROOT` 指定不同源／目标构建根，不能重叠。

物理调度用单调时钟推进，不能等自己产生的 `/clock`。物理步发布同一仿真时间域的 `/clock`。IMU、水压和仿真真值里程计沿用量测自身的 `Sample::GetTimestamp()`。双目使用同一绘制快照的时间，图像和 CameraInfo 同戳。MSIS 在实际渲染束的快照处取时，与对应的角度和量程一起保存，使同步、异步路径的逐束消息都不按回读完成时重打戳。声明无效的采样戳不以当前时钟填补。仿真时期按一次采集的仿真时钟计，不能把它当成 UTC 或 ROS bag 的主机接收时间。

## 录制与验证

从项目根目录执行。先确认编译和基线录制成功，再跑延迟试验。ROS 域和序号是示例，复跑时使用未占用的域和未用序号。

```bash
bash evidence/phase2/sample-clock-20261208/run_trial.sh baseline 20 178
bash evidence/phase2/sample-clock-20261208/verification/build_probe.sh
bash evidence/phase2/sample-clock-20261208/run_trial.sh delay 20 179
```

验证使用真值里程计自身采样戳作为同时间格的参考，不把它喂给估计器。ROS bag 不使用 `--use-sim-time`，保留主机接收时刻和消息内仿真采样戳两种记录。延迟试验只在模拟器进程插入四次可识别的发布等待，不进入生产配置。详见[采样时钟验证](../evidence/phase2/sample-clock-20261208/README.md)。

## 步骤 2-1 B0 回放与估计器启动

用上一步的新无延迟 B0 录包，在独立 localhost DDS 域给七路传感器／CameraInfo 和原有 `/clock` 加回放白名单。不要用 `ros2 bag play --clock` 额外生成时钟，也不播放原包中用来单独评测的真值、TF 和控制指令。[原时钟回放流程及实测](../evidence/phase2/b0-timed-replay-20261208/README.md)

验证官方 ROS 2 版本能否输出优化 VIO 位姿之前，使用当前 720p 仿真相机的 B0 内参和外参，不套用真实数据集的内参。由 [generate_b0_vio_config.py](generate_b0_vio_config.py) 读取录包 `CameraInfo` 与快照外参，用 [run_b0_vio_smoke.py](run_b0_vio_smoke.py) 验证真实节点。本机独立 Humble 原版构建已用新 B0 输出优化位姿。默认仍保留纯 VIO，不申报四路估计。[配置和参数依据](../evidence/phase2/b0-vio-config-20261208/README.md) · [节点实测](../evidence/phase2/b0-vio-estimator-20261208/README.md)

## 步骤 2-1 水压接入与步骤 2-2 声呐诊断

用[独立深度补丁](patches/svin2-ros2-gauge-depth.patch)、`--with-sim-depth` 和显式表压参数，按原采样戳将 Stonefish 水压接入 ROS 2 优化。已在 B0 和重录的 T2 验证实际新增深度约束。B0 缺水压时继续输出 VIO。[水压实测与复跑](../evidence/phase2/b0-depth-estimator-20261208/README.md)

在水压补丁之后应用[独立 MSIS 补丁](patches/svin2-ros2-msis-experimental.patch)，用 `--with-sim-sonar` 生成显式仿真配置。已在 B0/T2 通过离线四路冒烟，逐个核实声呐因子的原束与状态窗。B0 整段不发声呐仍输出相同的位姿时刻。T2 当前因子稀疏且单包轨迹误差较大，不作为视觉失效兜底或闭环依据。[B0/T2 开关对照及复跑](../evidence/phase2/sonar-fusion-20261208/README.md) · [阶段变更记录](../evidence/phase2/changes.md)

后续 T2 **初始化专项**不再用默认从 −180° 起扫的全圈路径。用录制器的 `--forward-startup`，让首束朝正前方，在 0° 到 +31.5° 原生往返，保留双目及原 T2 颗粒、侧流。全圈路径保留给覆盖性对照。分别推进两类约束：时空重叠且几何核验通过时做声视互证；无可用视觉时只在声呐独立匹配可观测的方向提供相对约束。每束保留原采样时刻，不把两次扫掠当同一时刻的图像。未验证可靠初值前，专项不接控制。 [前向实扫和复跑](../evidence/phase2/msis-front-startup-20261208/README.md)

## B1/T2 同流速诊断

使用配对的 B1 清水和 T2 参考浑水录包，按原采样戳对比 IMU 传播、视觉关联与优化后三个估计状态。诊断日志默认关闭。回放与声呐配准旁路均不接控制，真值只离线核对。增强图像可改善单包位置误差，但不能代替航向和可靠地标验收。[配对报告、复跑和声呐旁路](../evidence/phase2/b1-t2-slam-trace-20261208/README.md)

T2 固定结构重复扫描专项已在独立短扇区录包验证 3 对近静止站位的声呐相对配准，不使用图像或真值估计位姿。该结果只在持稳扫描、结构充分重叠的窗口成立，不代替移动中去畸变、阶段 2 闭环或实机验证。[独立录制、盲配准与真值评分](../evidence/phase2/msis-repeat-scan-20261208/README.md)

后续 T2 连续低速新录包的 3 对移动扫描均完成相对配准。恒速平移补偿在该工况没有净收益，未设置为默认，也未接入 SVIn2 控制链。进一步验证需覆盖跨扫描变速或斜移。[同包补偿 A/B](../evidence/phase2/msis-moving-deskew-20261208/README.md)

T2 纵向变速专项的独立重录原始数据通过时钟审计，三个变速扇区的盲配准仍通过小移动筛选。恒速平移补偿未降低同包总体水平误差，首包的逐束同戳冲突保留为拒绝案例。未放宽时间或几何门，未接控制。[变速评分与拒绝证据](../evidence/phase2/msis-variable-speed-20261208/README.md)

原 T2 多结构斜行的三对扇区均算出真实量级的横移，平移补偿在该单包降低水平误差。另录单墙沿墙移动负对照，三对均因观测几何退化拒绝，没有把沿墙方向猜成位移。两组均是局部离线试验，未改生产默认或接入闭环。[斜行和单墙负对照](../evidence/phase2/msis-observability-20261208/README.md)

两次录包另做水平方向性离线融合。墙面距离差只影响法向，不降低沿墙模型协方差；多结构带来两个方向的平移信息，但与本次会漂的惯导先验加权后比单用声呐相对平移差。这两个包未录双目，不等同于 SVIn2 多传感器或权重验收。[方向性离线对照](../evidence/phase2/msis-directional-fusion-20261208/README.md)

## 附加对照证据：T2 实时声呐断更与重获

T2 实时断更专项已在 Stonefish 的实际仿真推进链核验水平撤权，同步保留升沉和偏航。原窄扇区在侧漂后未能重获，后用宽前向扇区、实测更快声呐更新和等价拟合优化，验证推进分配器实际收到限幅缓启命令。恢复不是抗流定点验收，不启用估计闭环，不改默认控制链。[复测与剩余限制](../evidence/phase2/t2-live-acoustic-recovery-20261208/reacquisition.md)

## SVIn2 外点索引与启动状态

在深度和 MSIS 补丁之后应用[外点索引修复](patches/svin2-ros2-ransac-keypoint-index.patch)及[静止启动修复](patches/svin2-ros2-supported-stationary-startup.patch)。新构建默认无已确认静止输入，不会直接按零速度初始化。只有部署或录制时已确认设备在真实物理支撑下保持静止覆盖前 3 秒，才为估计器设置 `STAGE2_VIO_STARTUP_MODE=supported_stationary`。若来自设备的连续 IMU 数据不足或波动超出允许范围，则拒绝启动。漂移中的 ROV、仅仅没推杆、或控制程序的 `settle` 阶段均不满足声明条件。

没有可信运动初值的带流 T2 仍应报告未就绪。隔离回放可以显式选择 `legacy_replay` 对照早期初始化的误差，不用于估计反馈。回放工具的 `--expect-uninitialized` 会验证明确拒绝、不发位姿，且仍检查时钟及真值隔离。 [实现验证、固定机体正对照及仍待解决的问题](../evidence/phase2/vio-bootstrap-fix-20261208/README.md)

## SVIn2 相对位姿影子后端

独立适配实际 SVIn2 视觉输出，并在同一个影子接口另跑 T2 的声呐、IMU、水压相对约束。连接的两锚点允许分工切换，不对未知缺口补位，不发布给控制。这里尚未更改 SVIn2 本体。B0 掩蔽和 T2 降级是两个不同录包的证据，不拼接轨迹。 [输入契约、复跑和故障证据](../evidence/phase2/shadow-svin2-relative-20261208/README.md)

后续同一 T2 专项录包已做灯光真实过渡、原生四路和独立声呐对照。原生 SVIn2 确实使用了接入的声呐测距，但在视觉失去地标的暗段加入的因子为零。独立双锚点声呐在其中一个短窗提供了位移，尚未加入本体。开灯恢复没有证明水平轨迹恢复。 [同包对照与限制](../evidence/phase2/t2-optical-transition-20261208/README.md)

随后把其中一条冻结的双锚点位移加入隔离的原生 SVIn2 求解器。新约束不依赖视觉地标，使用源采样双时刻，在数据实际到齐后只更新水平相对位移。此验证只覆盖同一 T2 录包的一个有效片段，不改变原版、控制或其验收范围。 [原生开关回放](../evidence/phase2/t2-native-relative-20261208/README.md)

隔离构建已支持由 Ping360 前端按原始传感器时钟发布约束。另一份物理支架启动的 T2 录包复现了入图，入图后的短关灯窗口有改善，整段收益较小，仍需更多独立航迹验证声呐覆盖率。 [流式回放与独立录包审计](../evidence/phase2/t2-ping360-stream-20261208/README.md)

另在隔离的 T2 关灯回放中，使用由双目、IMU 和独立声呐对照生成的非零速度种子，验证了已经在运动时的原生 SVIn2 启动。种子仍由离线探针生成，声呐主导的初值未接入控制。 [动态启动试验](../evidence/phase2/svin2-dynamic-start-20261208/README.md)

### 无相机声呐水平纠偏的隔离旁路

`run_acoustic_native_proof.py --mode off --guarded-xy` 在无相机原生回放外启动独立水平诊断。它不发送 TF 或控制指令，原生姿态和 IMU 零偏照常由惯导处理。仅 `/stage2_diagnostic/xy_guard_odom` 的水平位置、速度被修正，`/stage2_diagnostic/xy_guard_health` 表明源量测是新鲜还是断更，并始终标为不具备控制有效性。正常部署不启动本旁路。参见[因果排查、三组回放与开放实现出处](../evidence/phase2/svin2-acoustic-horizontal-guard-20261208/README.md)。

## 阶段 2 近真线核对与交接

以[阶段小结](../evidence/phase2/phase_summary.md)和[独立任务对照目录](../evidence/phase2/stage2-acceptance-20261208/README.md)为准。验收使用独立 SVIn2 构建、原始采样时刻、物理支撑起步和明确分源。估计闭环的真值用于离线评测，不参与定位或推进。本轮仅对接和验证阶段 2，不以地图、回环或抗流锁点标记完成。
