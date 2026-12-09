# Stonefish 1.6 阶段 1 桥接与自扰

## 独立构建

在工程根目录执行：

```bash
bash stage1/bridge/build.sh
source scripts/env.sh
source stage1/bridge/setup.sh
ros2 pkg prefix stonefish_ros2
ldd "$(ros2 pkg prefix stonefish_ros2)/lib/stonefish_ros2/stonefish_simulator" | grep -i stonefish
```

源码快照、构建和链接目录在 `.local/stage1-bridge-16-stereo`，旧版试验构建仍保留在 `.local/stage1-bridge-16`。不会改写
`/home/awei/stonefish`、`/home/awei/ros2_ws`、`/usr/local` 或阶段 0 工程。
脚本固定核心 `e296941d93939f5a37bea6d7483da18b38f5be30` (v1.6)
与桥接 `96f0cbbd28622b2fc4064702e4f5eebaf2ad310d`，从本机仓库导出。
若需要改本地仓库路径可通过 `STAGE1_STONEFISH_SOURCE` 和
`STAGE1_STONEFISH_ROS_SOURCE` 设置。重新独立构建可用不同的
`STAGE1_BRIDGE_BUILD_ROOT`，不覆盖现有证据。不要混用 1.3/1.6 的
`libStonefish.so` 或 `libstonefish_ros2_interface.so`。

| 补丁 | 动机 |
| --- | --- |
| `stonefish-1.6-render-isolation.patch` | 物理线程不等 GPU 绘图队列锁，忙时只丢渲染快照。 |
| `stonefish-1.6-contact-move.patch` | 上游 `SimulationManager::AddContact` 移动 unique_ptr 后仍通过旧指针启用碰撞。改使用已持有的 `contacts_.back()`，保留接触输出。 |
| `stonefish-ros2-1.6-pwm-isolation.patch` | 推进队列 KEEP_LAST 1，在专用 ROS 执行器接收，物理线程不阻塞读取完整新命令。超过 1 秒无有效命令则推进置零。还修复 grouped PWM 错给独立 Push 写数组位置。 |
| `stonefish-ros2-1.6-humble-event-time.patch` | 保留本机已有 Humble 兼容改动，显式将事件相机头部转换为 `rclcpp::Time`。 |
| `stonefish-ros2-1.6-shutdown.patch` | 停机时先退出物理循环并等待线程，再释放仿真资源。ROS 关闭与时钟休眠并发时忽略已失效的 ROS context，不掩盖运行中的异常。 |
| `stonefish-ros2-1.6-uniform-current-handoff.patch` | ROS 回调只排队最新完整来流向量，由物理线程在步进间应用并发布回执。不在每次流体速度查询时抢锁。 |
| `stonefish-1.6-stereo-capture.patch` 和 `stonefish-ros2-1.6-stereo-pair.patch` | `ros_publisher` 同组的两台正频率 RGB 相机共用真实绘图快照及采样时间，回读到两眼同 ID 才成对发布。单目和声呐不改。 |
| `stonefish-1.6-graphics-timing.patch` | HUD 计时只读已经完成的 GPU 查询。`STAGE1_GRAPHICS_TIMING=1` 打开分段耗时。 |
| `stonefish-ros2-1.6-capture-only.patch` | `STAGE1_CAPTURE_ONLY=1` 在独立录包时关掉旁观视角的渲染，保留传感器视图和物理。默认继续显示旁观画面。 |
| `stonefish-1.6-camera-native-rgba.patch` | `STAGE1_CAMERA_READBACK=rgba` 从已翻转的颜色附件以 RGBA 读入 PBO，使用复用的 CPU 缓冲去掉 alpha，ROS 仍是 `rgb8`。阶段 1 的 720p 档启用，旧读回可回退。 |
| `stonefish-1.6-sonar-update-handoff.patch` | 渲染线程以原子操作取走物理线程挂起的声呐更新请求，保留单请求合并语义，不改原始声束计算、视图预算或预览。 |
| `stonefish-1.6-msis-external-preview.patch` 和 `stonefish-ros2-1.6-msis-external-preview.patch` | `STAGE1_MSIS_EXTERNAL_PREVIEW=1` 时跳过 MSIS 原生彩色图绘制、GPU 回读、ROS 彩色图发布和窗口叠图，保留声束计算、原始回波回读与发布。 |
| `stonefish-1.6-msis-async-readback.patch` 和 `stonefish-ros2-1.6-msis-sample-metadata.patch` | 可选 U8 原始读回，最多 3 个在途缓冲。渲染调度零超时检查 GPU 完成状态，只映射已完成的结果，按提交顺序发布。每份回波沿用它自己的扫角和量程。 |
| `stonefish-1.6-msis-stage-profile.patch` | 在外置或关闭预览且启用 U8 异步回读时，可用 `STAGE1_MSIS_STAGE_PROFILE=1` 记录请求、合并、调度、完成，以及渲染、分箱、回波汇总、纹理复制的分段 GPU 时间。默认不启用。 |
| `stonefish-1.6-stereo-readback-isolation.patch` | 将启用的 RGBA 双目回读从绘图锁内移出，以零超时围栏轮询。左右眼此前的缓冲未全部取回时不渲染下一对。候选开启时，已到期的声呐和双目可同轮提交。 |
| `stonefish-1.6-spectator-present-rate.patch` | 选择 `--spectator-hz 5` 等上限时，复用上次旁观画面并限制窗口呈现频率，不让每次传感器渲染都等待窗口交换。未选时旁观行为不变。 |

PWM 超时从本机回调收包时刻计算，不等同于真实设备端到端新鲜度。
物理线程不依赖渲染锁，但画面/声呐图像仍可能有丢帧与延迟，
不能把此补丁当作量测采样时间同步。

主场景双目使用 `stereo_group="inspection"`，仅在 ROS 系统时钟模式下启用；两眼 Image/CameraInfo 的头写实际绘图快照的主机时间，不写读回时刻。这个机制只覆盖组内 RGB，不能视为相机与 IMU、水压或声呐的全局外同步。`STAGE1_STEREO_TRACE=1` 可记录每对图像的快照 ID、采样时间及 ROS 发布耗时。

`msis_preview.py` 是独立 ROS 2 进程，取最新原始回波图上色，保留输入消息头。场景的量程和颜色配置由阶段 1 运行入口传给它。它不消费或反馈 `last_beam`，也不参与估计和录包；彩色图用途仅为观察。若独立播放历史数据且重新跳到更早时刻，与回放一起重启它以重置时间戳去重。

异步读回保持原生声学计算和 U8 图像格式，但不保证 GPU 总负载下的扫束速率。队列满时请求保留，尚未提交的更新仍可能合并。正常停止时可能有末尾束留在 GPU 队列中，开启 `STAGE1_GRAPHICS_TIMING=1` 可从 `STAGE1_MSIS_READBACK_TOTAL` 核对提交、已发布和在途数。声呐头时间戳仍是发布时刻，不是 GPU 提交、采样或传感器外同步时间。

声呐专项计时先检查查询结果可用性再读值，计时槽满时只略过计时、不略过声束。GPU 阶段跨度、CPU 观察到 GPU 完成的延迟和 ROS 话题时间戳是不同口径，用途为诊断，不能将阶段 p50 相加当作端到端延迟。[T5 对照](../../evidence/phase1/previews/msis-stage-profile-20261207/README.md)

## 1.6 现有接口

- `ROS2ScenarioParser::ParseVelocityField` 支持 Uniform 场子标签
  `<ros_subscriber velocity="/stage1/current/velocity"/>`。消息
  `geometry_msgs/msg/Vector3`，分量 NED、m/s。T3/S1/D1/T5 可周期更新同一个场。
  专用阶段场景只有一个 Uniform 流场。录包内 `/stage1_sim/current_velocity_applied` 是
  物理线程已写入场的向量，不是水中流速计读数。
- 机器人级推进订阅 `<ros_subscriber thrusters="..."/>` 收
  `std_msgs/msg/Float64MultiArray`。采用场景 `normalized_setpoint=true`
  时输入是 `[-1,1]`，`ThrusterState.setpoint` 则仍是内部 rad/s；
  `thrusters_state.thrust` 是按 XML 顺序的实际有符号牛顿力。
- `Push` 已由 1.6 `ROS2ScenarioParser::ParseActuator` 原生接收
  `<ros_subscriber topic="..."/>`，类型 `std_msgs/msg/Float64`，
  单位 N。解析器不把 Push 算入 grouped PWM 数组。原始 1.6
  `SimulationStepCompleted` 错把 Push 用作额外 PWM 项，故使用本桥
  跑带 Wake 执行器的正式试验，不使用未修正的 1.6。
- `MSISScanReady` 原生有 `last_beam`，消息头用桥接回调时钟；
  尚不是阶段 2 定义的采样时刻。水流更新/独立 Push 原生回调仍在
  常规 ROS 执行器，不扩张本次 PWM 快速链的隔离保证。

## 可独立开关的等效自扰

用普通阶段 1 runner 的 `--wake`，或者对**已生成含六个 Push 的场景**：

```bash
python3 stage1/bridge/wake_node.py --robot path/to/rendered/robot.scn --enabled
ros2 service call /stage1/wake/enable std_srvs/srv/SetBool "{data: false}"
```

不加 `--enabled` 默认关闭。监听 `/bluerov2/thrusters_state`，20 Hz
将每个推进器的有符号推力投影到艇体轴。等效损失力反向作用，按
`r × F` 算艇体原点力矩，经一阶滞后叠加种子噪声，再用主场景现有
六个正交差分 Push 注入动力学。实际合成力指令记录在
`/stage1/wake/wrench`（艇体坐标），它是指令，不是力传感实测。
各 Push 有自身 0.3 s 超时，不会在外部节点退出后永久维持扰动。

| 参数 | 首版估算 | 说明 |
| --- | --- | --- |
| k₊ | 0.04 | 正向损失比例，待实测标定 |
| k₋ | 0.12 | 反向损失比例，按路线取 k₋ > k₊，非 CFD 结果 |
| τ | 0.35 s | 指令到尾流稳态的一阶滞后，待实测 |
| seed | 42 | 固定相同 seed 做对照，随机样本序列可重复 |
| 力噪声比例 | 0.01 | 相对最大绝对单推力；力矩噪声另乘 0.10 m |
| Push 允许范围 | ±40 N | 每路场景与节点统一，必要时限幅 |

关闭、上游推力消息无效或失联时输出零。首组海况运行保持关闭，
另做同工况 `--wake` 对照。标定前不把扰动量级列为真机指标。

## 快速验证

```bash
source stage1/bridge/setup.sh
PYTHONPYCACHEPREFIX=/tmp/stage1-bridge-pyc python3 stage1/bridge/test_wake_math.py
bash stage1/bridge/smoke_headless.sh
```

数学测试验证正反系数、力矩杠杆、六路 Push 正反映射和限幅。
headless 冒烟删除临时副本中的相机和 MSIS（1.6 正常要求这些为图形仿真），
不运行窗口，也不占阶段 1 主运行的 ROS 域。它验证船上六个 Push
不会污染八路 PWM、推进器会接收 PWM、Wake 指令有幅度，以及静默
1 秒后推进设定回零。最后发送 SIGINT 并在 `process-exit.json`
分别核对仿真器和自扰节点都正常退出。这个快检不代替图形故障注入、
完整仿真流水线或正式海况验收。

用 `bash stage1/bridge/measure_saturation.sh` 可复测推进限值。它仅在
B0 临时副本固定艇体、移除视觉传感器，保持静水、关闭自扰，不改
推进模型。前后各连续发布 5 秒四路水平满推指令，取最后 1 秒的
实际推力、转速和沿艇体 X 轴的合力，核对里程计线速度为零。
`summary.json` 给出合力中位数和范围，`samples.csv` 保留稳态样本。
这是仿真静推力基准，不是实艇额定推力或带流推进保证。
