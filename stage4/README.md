# 阶段四 · 松杆定点与抗流验证

按 v19 的手动路线做松杆锁存、零速度刹车、限速回拉、定点保持。运行层首先用 B0 及真值反馈单独验证控制逻辑和执行段。在估计闭环中只准入 SVIn2 水平状态，仿真真值不得进入控制，深度独立。未接入的阶段四逻辑不改变阶段二/三的控制默认。

- `station_hold.py` 是不发推力的源戳逻辑核。只在合法回中沿锁存回中时刻状态，支持回拉方向否决、速度滞回、手动立即接管和失效清锚。ROS 接入方需要在回中时间对齐已准入水平姿态、航向和独立表压深度。向下游传入的受限速度和方向否决不得被目标点绕过。
- `run_hold_actuation_preflight.sh FIXED_B0_CONFIG NEW_OUTPUT_DIR` 保持艇体固定，在独立 ROS 域上通过真值路由、已安装的 50 Hz 分配器和 Stonefish 实测实际推力阶跃。使用冻结快照，不会从固定架结果推断摇杆回中停距，亦不是正式 BR/H 矩阵。
- B0 自由艇体正式 BR/H 测试按既有文档用人工手柄输入，先真值表 A，再 SVIn2 表 B。有流 H3 固定同一场景及同一控制设置对比扰动观测器开关。记录真实漂移、估计漂移、限幅和推力抖动。后续再进入 T2/T5。

## B0 自由艇体功能冒烟

本运行使用程序发布标准 ROS Joy 消息，在 B0 启动支撑解除后前推、回中，并记录现有推进器分配器驱动自由艇体的实测仿真响应。默认使用真值水平反馈。SVIn2 对照须显式切换，深度始终用独立 Bar30 压力。回中源戳锁点，先给零水平速度参考刹车，再在已知空旷走廊内回拉。走廊与场景接触订阅是本地实验保护，不是在线感知避障。不会接入活动飞控。

在已有源戳版 Stonefish 1.6 构建的仓库根目录运行。DDS 域须为空闲隔离域，序号换到新值。

阶段四双目验证使用[原生 720p 独显复跑手册](720p_gpu_handoff.md)。下方未显式指定分辨率的命令保留历史 480p 对照口径。

没有独显时可并行做[无渲染真值验证与评测](local_truth_validation.md)，它不改变 SVIn2 或 720p 的输入和默认配置。

现场演示按[同一轮实时演示流程](live_demo.md)组织。各单项测试过不等于已完成整场演示。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
python3 stage4/run_b0_hold_smoke.py --sequence 4 --domain 214
```

运行保留原始 ROS bag、控制 JSONL、启动日志和配置快照。退出为零要求通过 `hold_score.json` 的脚本功能检查，状态依次为刹车、回拉、保持，持续保持至少 10 秒。结果不计入正式人工表 A，也不能证明 SVIn2 表 B 或抗流达标。保持状态持续时间不等于全程在 ±5 cm 内。

## SVIn2 反馈与离线真值审计

在相同 B0 工况下，`--feedback-source svin2` 启动阶段二四路估计与准入路由，控制端不订阅真值。启动支撑解除后先保持零水平指令，在同一估计源历元连续新鲜至少 600 ms 才开始 Joy 刺激。位置和速度继续使用 250 ms 时效门。新鲜 Joy 回中后，只要估计速度仍准入，先发零速度参考制动。锁点必须等到同历元准入状态夹住 Joy 源戳后才成立。B0 原生估计约 10 Hz，允许的夹点间距 120 ms，不使用外推或真值退路。若移动后反馈失效，该试次中止。

```bash
build=evidence/phase3/T2_svin2_full_target_qr_build_01/summary.json
python3 stage4/run_b0_hold_smoke.py --sequence 10 --domain 213 \
    --feedback-source svin2 --svin2-full-qr-build "$build"
run=evidence/phase4/B0_svin2_hold_smoke_10
python3 experiments/audits/audit_hold_smoke_truth.py "$run" --out "$run/truth_audit.json"
```

可选 QR 构建由阶段三的谱系摘要校验，不覆盖阶段二默认构建。若要复现实验室降墙钟节奏对照，先用 `stage4/build_hold_paced_sim.py --out .local/NEW_BUILD` 建隔离仿真二进制，再给运行器加 `--wall-pace .60 --paced-simulator-build .local/NEW_BUILD/build_provenance.json`。保持的是仿真源钟下的 100 Hz 物理和 50 Hz 控制周期，降速只用于功能与算力分离，不能作为实时性能证据。控制评分是估计系统内部值，离线评分以仿真记录中 Joy 回中时的真实位置为基准，两者不能混报。

### 原速诊断选项

- `--dispatch-on-pair` 让 SVIn2 同戳的位姿和质量到齐后立即运行原有准入检查，周期心跳与独立压力保持原节奏。仍拒绝过期、未来戳、无效协方差与跨历元数据。该开关不承担补足定位的职责。
- `--demo-pose-gap-neutral` 仅用于原生 720p 原速 B0 演示，维持原 250 ms 准入。位姿刚过期时仅输出一拍零水平／零艏向和独立新鲜 Bar30 支持的悬浮推力。30 ms 内没有同历元的下一有效位姿和新鲜 Joy，就按原保护停下。该拍打断连续保持计时，不得当作定位延迟已修复。与前述独立双消息到齐用的 `--demo-pair-neutral` 互斥。
- `build_hold_stereo_timing_core.py` 从冻结 1.6 重链接独立探针。传入 `--render-core-probe` 可以按双目原戳记录提交、围栏和回读时间。GPU 围栏耗时包含排队、执行和轮询等待，不是 shader 的运行时间。可用 `--omit-stereo-gpu-trace` 做同配置无逐眼日志对照。
- `--render-profile spectrum-on-draw` 或 `spectrum-optical-only` 仅对无波浪海洋的探针生效。没有新画面或只有声呐绘制时分别省略波谱纹理计算。波相位、每次绘制的粒子积分与水流上传保持，恢复光学绘制时仍计算波谱。开启波浪时沿用原有路径，避免影响水深、压力或水动力。
- `build_hold_fast_stereo_poll.py` 是另外一个独立桥接探针，可以在同一 GL 线程更频繁地轮询完成围栏，也可调整完整绘制回调。改变完整绘制周期的结果须单列，不假定粒子逐像素等价，也不能以请求频率代替录包里的实际频率。
- `audit_hold_latency.py RUN --window task` 按精确源戳拆分双目、原生估计和准入耗时。启动窗口与正式动作窗口分开，控制实际使用的源戳年龄也与相邻估计的覆盖间隔分开。原速要求由录包时钟实测墙钟比，并另跑离线真值审计，不能只看启动参数或估计侧通过标志。
- 优先复现的配置保持 640×480 原始双目与 10 Hz。加 `--estimator-image-height 360` 只在 SVIn2 的订阅端处理 480×360，不改录制与建图输入，并让原生配置读取器只缩放一次焦距和主点。它和降低仿真相机栅格的 `--camera-height 360` 是两种不同的对照配置。分别保存真实精度，不代替浑水工况复验。
- 比例制动 `--proportional-brake` 和近零力保护 `--limit-brake-integral` 都只用于诊断速度过零后的残余反推。该试验不放宽低速驻留或任务时限，不替换当前默认内环。

原速候选复现使用已核验的 QR 构建，并只在隔离进程加载波谱探针。

```bash
python3 stage4/build_hold_stereo_timing_core.py --out .local/stage4-render-verify
python3 stage4/run_b0_hold_smoke.py --sequence 90 --domain 213 --feedback-source svin2 \
    --svin2-full-qr-build "$build" --render-core-probe .local/stage4-render-verify/build_provenance.json \
    --render-profile spectrum-optical-only --dispatch-on-pair --estimator-image-height 360
```

## 早期独立规划演示 · 不计定点验收

只验证规划能否用深度绕过横跨通道的管道。使用已知仿真障碍图，不接 ROS、定位、地图接收或控制。坐标采用 NED，第三轴为深度，向下为正。

从仓库根目录执行，证据目录必须是新目录。

```bash
python3 stage4/run_pipe_underpass_demo.py --out evidence/phase4/pipe_underpass_01
```

同一次运行检查三组场景。

- **二维对照**固定起点深度，在管道前返回无路。
- **三维路线**由规划器找出下潜、管底通过和回到终点原深度的路径。
- **深度限制反例**把最大下潜深度限制在可通过范围以外，应返回无路。

查看 `pipe_underpass.png` 的侧视和三维视图。`summary.json` 记录每组结果、路径长度和净距，`route.csv` 保存三维航点，`run.log` 和 `config_snapshot` 用于核对当次运行。退出码为零表示三组结果都满足预期。该演示不证明实际声呐已获得三维净空，也不属于估计位姿驱动的闭环或 Jetson 算力验收。

## 三维体素输入

`run_pipe_volume_demo.py` 只把原管道模型作为生成测试地图和事后计算净距的依据。规划器读取已落盘的三维体素，不知道管道方程。体素明确区分已观测自由、占据、未知，只允许在满足艇体半径加余量的已观测空间内搜索。定深、管底未知、管底阻断均须无路。

```bash
python3 stage4/run_pipe_volume_demo.py --out evidence/phase4/P01_pipe_voxels_01
```

`import_octomap_leaves.py` 把阶段三原生 OctoMap 的观测叶节点转换为同一输入契约。源 `stage3_map` 为 Z 向上，XYZ 转本地 NED 的 X、−Y、−Z，不声称获得绝对经纬或海面深度基准。保留无观测体素，规划不把投影栅格或机械声呐回波沿高度拉伸。

```bash
python3 stage4/import_octomap_leaves.py \
  --leaves evidence/phase3/B0_native_octomap_snapshot_01/observed_leaves.csv \
  --frame stage3_map --resolution .1 --out evidence/phase4/B0_estimated_volume_01
```

需要查询已估计地图路径时显式传入三维 `--start` 和 `--goal`。B0 原生地图是常规场景，并没有本演示的横管，且在 0.40 m 半径加 0.15 m 余量下没有通过净空检查的三维体素。本地回放只证明 3D 地图接口和未知拒绝，不代表估计管底已可通行。
