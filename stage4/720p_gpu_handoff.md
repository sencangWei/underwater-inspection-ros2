# 阶段四 · 原生 720p 双目复跑

B0 自由艇定点的目标配置为双目采集和 SVIn2 处理均使用 **1280×720**，`resizeFactor=1.0`。两目仍请求 10 Hz，水平视场仍为 75°。按 Stonefish `ROS2Interface::GenerateCameraMsgPrototypes` 的方像素投影口径更新像素内参，`fx=fy≈834.064`，`cx=640`，`cy=360`。双目外参、IMU、逐束声呐、Bar30、控制准入阈值均不变。旧 480p 或内部 360p 仅用于历史诊断。

## 主机准备

GitHub 保存运行入口、配置来源和审计脚本，不保存录包、编译目录或机器专用路径。新主机需要 ROS 2 Humble、仓库的 `install` 控制与场景资产、阶段二源钟版 Stonefish 1.6 core/bridge、SVIn2 基线与依赖、全目标 QR 候选和该主机上有效的构建谱系摘要。时间戳组件见[阶段二构建说明](../stage2/README.md)。QR 摘要校验本机基线和候选的实际哈希，不把本机摘要单独复制到另一台机器当作构建证明。匹配的构建根已就位时，可用 `experiments/probes/build_t2_full_target_qr_probe.py` 生成新的隔离候选和摘要。未经该运行器的构建验证，不把另一构建宣称为等价复跑。

给 Stonefish 使用的同一环境准备 NVIDIA OpenGL 上下文。`nvidia-smi` 看得到卡不代表渲染已经上卡。在 GPU 主机仓库根目录、对应的 `DISPLAY` 环境中运行以下预查。将 `build` 改为目标机经校验的 QR 摘要路径。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
build=evidence/phase3/T2_svin2_full_target_qr_build_01/summary.json
python3 stage4/preflight_hold_720p.py --require-nvidia --qr-build "$build"
```

### 无桌面容器

桌面 GLX 不是唯一可用路径。AutoDL 4090D 已验证独立 SDL 2.32.10 的 EGL `offscreen` 后端。系统没有 `DISPLAY` 时，不要用软件渲染代替。在已经安装的容器使用 `source /root/autodl-tmp/stage4/activate-720p.sh`，或在另一容器先加载 `/opt/ros/humble/setup.bash`、本仓库 `install/local_setup.bash` 与源钟桥，再配置如下。

```bash
export SDL_VIDEODRIVER=offscreen
export LD_LIBRARY_PATH="${STAGE4_SDL_LIBRARY_DIR:?set the tested SDL2 library directory}:$LD_LIBRARY_PATH"
python3 stage4/preflight_hold_720p.py --renderer-probe sdl --require-nvidia --qr-build "$build"
```

Ubuntu 22.04 的源码安装使用 `install/local_setup.bash`，不链载其他本机工作区。若从 colcon 的开发链接安装迁移，除解引用 `install/`，还要带上 `build/{stonefish_control,stonefish_thruster_manager,underwater_inspection}` 下的 Python 包、egg 元数据和 `pythonpath_develop.dsv`。本次复用的是同绝对路径下的冻结二进制与着色器、模型资产，未上传凭据或录包。SDL 取自 [官方 2.32.10 发布](https://github.com/libsdl-org/SDL/releases/tag/release-2.32.10)，在兼容 Jammy 上启用 `SDL_OFFSCREEN`、`SDL_OPENGL`、`SDL_OPENGLES` 的共享构建，未替换容器系统驱动。

## 原速跑法与证据

预查通过后，换未用的序号和空闲 DDS 域。保持原速，不传 `--wall-pace` 或 `--estimator-image-height`。这是 `svin2` 反馈的程序手柄冒烟，真值只用于离线评测。

```bash
python3 stage4/run_b0_hold_smoke.py --sequence 91 --domain 213 \
  --feedback-source svin2 --camera-height 720 --dispatch-on-pair \
  --trace-visual-support --svin2-full-qr-build "$build"

run=evidence/phase4/B0_svin2_hold_smoke_91  # 未完成时使用实际生成的 _failed 目录
python3 experiments/audits/audit_hold_stereo_profile.py "$run" --require-native-raster --out "$run/stereo_audit.json"
python3 experiments/audits/audit_hold_visual_support.py "$run" --window whole --out "$run/visual_audit.json"
```

新 GPU 的第一次着色器和场景初始化可能超过默认 65 秒外部进程看门狗。AutoDL #91 在场景加载时被该看门狗收尾，未进入 `/clock`。复跑用 `--wall-timeout-s 180` 给启动过程留时间，不更改 250 ms 准入、控制周期、10 秒保持或仿真墙钟速度。

若 SDL `offscreen` 上装饰性加载线程争用 EGL 表面，使用 `stage4/build_hold_offscreen_loading.py --out .local/NEW_OFFSCREEN_BUILD` 生成隔离库。运行器可加 `--render-core-probe .local/NEW_OFFSCREEN_BUILD/build_provenance.json --omit-stereo-gpu-trace`。实际生效必须在日志中出现 `STAGE4_OFFSCREEN_LOADING_THREAD=disabled`。这只改无桌面启动过程，并跳过未构建的摇杆模块初始化。场景渲染、相机、声呐和物理仍在原入口运行。

若进入任务，用 `audit_hold_latency.py --window task` 和 `audit_hold_visual_support.py --window task` 分别保存延迟与控制器所用位姿的特征统计。未进入任务改看 `--window prefix`；不要把启动阶段的特征数当作定点期间的证据。只有闭环完成才用 `audit_hold_smoke_truth.py` 计算真实误差。主要比对原生分辨率、配对率与断帧间隔、端到端反馈年龄与超时次数、以及刹车／回拉／保持是否完成。视觉审计报告的是每目关联到已初始化地标的观测数，不是几何内点数或达标门槛。B0 跑通后再到浑浊度和流场工况验证，不能用 B0 特征数承诺浑水可用。

无桌面运行仍会录制 ROV 相机画面。结束后有 FFmpeg 的机器可用 `python3 stage4/export_hold_camera_clip.py "$run" --seconds 10 --out "$run/left_sensor.mp4"` 导出左目视频。它是原始录包的传感器视角，不是第三人称或按原间隔回放。性能判断仍看原始源戳审计。

## Intel 核显参照 · 2026-12-10

两次均核实录包左右目原生 1280×720、对应 CameraInfo、原样输入 SVIn2。每项一次，只用于定位，不构成正式表 B。

| B0 / SVIn2 | 双目实测（仿真源钟） | 结果 |
|---|---|---|
| #49 原速 | 118 对，7.82 Hz，最长间隔 260 ms | 启动时左右目关联观测中位数约 58／59。估计反馈多次过期，未放行前推。 |
| #50 墙钟 0.60 倍 | 267 对，10.00 Hz，最长间隔 130 ms | 进到保持约 6.3 s，末尾估计反馈过期中止。任务中 198 个控制实际使用的估计位姿均能对上优化日志，每目关联观测中位数 83／82.5。 |

#50 的任务段控制反馈年龄 P95 为 200 ms（仿真源钟），最后路由判定的旧值年龄为 400 ms。任务内成对图像到原生里程计的墙钟延迟中位数 57 ms、最大 435 ms。双目均值接近 10 Hz 后仍发生延迟尖峰，因此上独显后还要分开检查渲染和 SVIn2 后端，不能仅凭平均帧率判定完成。

本机证据目录为 `evidence/phase4/B0_svin2_hold_smoke_49_failed/` 和 `evidence/phase4/B0_svin2_hold_smoke_50_failed/`。主要文件为 `stereo_audit.json`、`visual_audit.json`、`pilot.jsonl`、`run.log`，#50 另有 `latency_audit.json`。


## 4090D 原速复验 · 2026-12-10

#103–#108 使用原生 1280×720、1× 墙钟、全目标 QR 和现有 250 ms 准入门。实测 #103 的 93 对双目为 10.00 Hz，无左右落单。时效不足发生在有效估计／控制链路，不应认作相机降频。#107 对 127 组双目按 GPU 快照精确计时，从首次绘制到两目回读完成中位 26.72 ms，双目录包齐备到原生估计中位 86.13 ms。其余相机约 54 ms 的采样到录包耗时包含这个 GPU 段，不能叠加。关闭额外视觉跟踪打印没有让原速通过。

完整 QR 提取雅可比 1/4 线程 A/B 的提取中位约 1.98/2.03 ms，未改善端到端，保留单线程；下面的 QR 投影与边缘化路径属于 CPU。显式将清水诊断关键帧 3→2、无浪光学波谱门均未清除时效超时，不作为新默认。独立实际起点规划也仍需观测真实艇位周围空间。

云端退出时的 SIGSEGV 崩溃由 GDB 定位在 EGL 被释放后的 `OpenGLConsole` 析构。隔离构建 `build_hold_offscreen_loading.py --orderly-teardown` 在 offscreen EGL 仍有效时释放场景、GUI、渲染管线与 GL 控制台，保留普通日志控制台。默认构建和非 offscreen 后端不改。不将过去录包收尾异常改写为通过。

[4090D 原速与逐次故障证据](../evidence/phase4/4090d_original_rate_20261210/README.md) · [实际起点查询](../stage3/live_bay_actual_start.md)

### 后续原速定位试验

#109～#112 原生 720p 实测原速，均未完成估计锁点。#109 匹配入队中位 0.19 ms，瓶颈已不是旧版启动积压，而在单帧检测、关联及后端尾部耗时。Map 地标质量快路不改变 Hessian，仅减少不需要的导数，A/B 中位 96.15→92.02 ms，但没有跨过控制时效线。显式 `--physics-workers 4` 是已有 Stonefish solver 的独立超订阅诊断，不是新的默认。勿用本实验宣称 1× 通过。 [逐次证据](../evidence/phase4/4090d_latency_t2_720p_20261210/README.md)

#113/#114 又独立比较了原生 720p、1× 下每眼 160/120 特征预算。少特征减轻了负载，但两臂仍触发原时效门，视觉地标支撑也下降。保留 160 演示默认。旧 480p 同包的 Dense Schur 对照也未解决最坏耗时。独立 IMU 预测若再做，保留优化校正源戳和原时效保护，在隔离诊断证明误差、协方差和连续性后才考虑给控制使用。 [720p 逐次证据](../evidence/phase4/b0-feature-budget-20261210/README.md) · [Schur 对照](../evidence/phase3/B0_dense_schur_replay_01/README.md)

#115 保留原始 720p，但 SVIn2 内部改为 640×360，仍有位姿达到 260 ms。#117 以原生 720p 比较匹配前保守投影筛选，也未越过时效门。两种只作为显式可复跑的诊断，不改变默认或整场的 720p 原速口径。 [复验和原速失败证据](../evidence/phase4/b0-720p-followthrough-20261210/README.md)
