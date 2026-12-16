# Stonefish 1.6 近海场景

以服务器《stonfish仿真验证SVln2.md》第 3 章为主线。1.3 的阶段 0 工程、模型源资产和服务器原稿不改。构建阶段 0 的控制器和模型资源后，在本项目根目录执行：

```bash
bash stage1/bridge/build.sh
bash stage1/run_case.sh B0 1
bash stage1/run_matrix.sh
```

运行脚本选取独立安装的 1.6 bridge/core，固定参考轨迹经阶段 0 的位置控制器执行。只运行本机 ROS 2 隔离域。每次生成 evidence/phase1/工况_truth_序号。源 XML 只维护一套。失败不覆盖，换未用过的序号复试，不把控制参考轨迹当成定位算法。

- [海况矩阵](config/sea_conditions.md) 定义八个主工况。定位流速与流向的单独影响时配对运行 T2、S1、D1、T5；旧 T3 可显式单跑。
- [场景和接口来源](scenes/README.md) 记录模型、XML 标签、推进系数、传感器外参与待标定项。
- [阶段证据](../evidence/phase1/phase_summary.md) 有逐项验收状态、记录路径、失败和前置条件。
- rosbag2 以 SQLite 保存。审计示例：

```bash
source scripts/env.sh
source stage1/bridge/setup.sh
python3 stage1/tools/audit_bag.py evidence/phase1/B0_truth_01/raw \
  --out-dir evidence/phase1/B0_truth_01/audit \
  --sample-at straight=11 --expected-hz left=10 --expected-hz right=10 \
  --expected-hz imu=50 --expected-hz pressure=10 --expected-hz msis=20
```

阶段 1 的消息头与录包时刻均原样保存。未完成采样 tick 对齐及 SVIn2 移植，审计得到的频率/曝光图不能替代真实采集标定或控制精度验收。

正式双目使用同一绘图快照采样。单独录包可用 `STAGE1_CAPTURE_ONLY=1 bash stage1/run_case.sh B0 <新序号>` 跳过旁观画面的渲染，不改传感器的光学配置。双目、IMU 和声呐之间的采样时间对齐仍需单独验证。[双目与驱动诊断](../evidence/phase1/previews/stereo-sync-20261207/README.md)

仿真双目默认仍为 640×480。`--camera-profile 720p` 选择 1280×720，并让本地 1.6 核心用 RGBA 从帧缓冲读回，在发布前还原成同样的 `rgb8`。可加 `STAGE1_CAMERA_READBACK=legacy` 回到旧读回路径用于对照。原场景的声呐、Jerlov 和海流配置不受此参数影响。[读回验证](../evidence/phase1/previews/camera-driver-readback-20261207/README.md)

T5 声呐的目标为 20 束/秒。完整双目录包需使用下方的异步模式；全速 Stonefish 旁观仍可能抢占 GPU。以 bag 对照为准，不把场景配置频率作为实测。[分段诊断、修复与实测](../evidence/phase1/previews/msis-stage-profile-20261207/README.md)

完整录包可用 `STAGE1_CAPTURE_ONLY=1 bash stage1/run_case.sh T5 <新序号> --camera-profile 720p --msis-preview external --msis-readback async`。原始 `/bluerov2/msis/last_beam` 和 `/bluerov2/msis/image` 保持更新，独立进程从最新回波图生成最高 5 Hz 的彩色俯视图，可在 RViz 的 Image 视图选择 `/bluerov2/msis/display`。外置模式不在 Stonefish 窗口内绘制声呐叠图。普通启动默认 `legacy`，`off` 关闭彩色预览但保留原始数据。项目构建才支持 `external` / `off`。

本机 T4 单独录包可在上面的 720p 异步命令末尾加 `--capture-present-hz 20` 减少窗口负担。它只在 `STAGE1_CAPTURE_ONLY=1` 时可用，限频的是窗口重绘、HUD 和画面呈现，不是声呐或双目。未给这个参数时，旧启动默认保持不变。不要与 `--spectator-hz` 同时使用。选项不能代替逐次录包审计，已记录一次 T4 同配置低频。[T4 逐次录包证据](../evidence/phase1/t4-swap-pacing-20261208/README.md)

需要旁观窗口时去掉 `STAGE1_CAPTURE_ONLY=1`，在其余参数不变的前提下加 `--spectator-hz 5`。只限制旁观视角重绘和窗口呈现，不限制虚拟双目或声呐的设置频率。720p 异步录包或限频旁观下，双目也在锁外取回已完成快照，允许到期的一组双目和一束声呐同轮提交。原始声呐 ROS 消息头仍由桥在发布时生成，不视为精确采样时间。[T5 对照与逐次验收](../evidence/phase1/previews/msis-stage-profile-20261207/README.md)

## 中文桌面展示

双击当前桌面的「海底环境展示」。也可从仓库根目录运行
`stage1/preview/start.sh`，或用 `stage1/preview/install_shortcut.sh` 重装快捷方式。
关闭 Stonefish 窗口即结束展示。再次启动时，场景从默认斜俯视开始。
右键拖动旋转，中键拖动平移，滚轮缩放，K 打开中文操作提示。

展示默认以 USGS 夏威夷 Coconut Island 的 0.25 m 多波束实测裁块为底模。
巡检区叠加人工低脊、凸起和浅沟，外围有岩肩、岩块和冷水珊瑚造型，原始裁块不变。
巡检板、管线、立柱、灯光、材质及水体仍是仿真元素。
展示在独立 ROS 域运行，不启动控制器或录包，不改 B0/T 系列及已有验收证据。
参见[展示地形说明](preview/terrain.md)和 [USGS P9KACPGU 数据发布](https://doi.org/10.5066/P9KACPGU)。
