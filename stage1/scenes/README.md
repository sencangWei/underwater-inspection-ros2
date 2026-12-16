# 阶段 1 近海场景模板

`world.scn.in` 为唯一主场景模板。渲染器输出同目录的 `world.scn`、`robot.scn`、`seabed_u16.png` 和两份 `prop_*.obj`，场景运行时以原项目已安装的 `stonefish_description` 共享目录为相对资源根。主模板的外部插值是 Python `string.Template`。其中 `$$(arg ...)` 要先还原为 `$(arg ...)`，后者是 Stonefish 自己的 include 参数。

| 文件 | 外部参数 |
| --- | --- |
| `world.scn.in` | `scene_dir`、`jerlov`、`current_x/current_y/current_z`、`spawn_x/spawn_y/spawn_z`、`usbl_scene_xml`、`obstacle_xml` |
| `robot.scn.in` | `scene_dir`、`dvl_xml`、`usbl_robot_xml`、`wake_xml` |

- 基线出发点为 `[-5,0,2.5]`，保持原 NED 航向。额外的同位姿水体标定从同一主场景替换初始位置，不另写场景。
- `obstacle_xml` 默认读取 `obstacle_off.xml`，不应省略障碍。开关通过 `obstacle_on.xml` 改变同一个对象的轨迹，名称、几何、材质和碰撞属性不变。
- `dvl_xml` 默认留空，DVL 模型留在本体，仅不发布。启用用 `dvl_pub.xml`，锁定 `/bluerov2/dvl` 与 `/bluerov2/altitude`。
- USBL 两个片段默认留空。预留本体安装点 NED 身体坐标 `[0.15,0,-0.20]`、设备 5，独立世界应答器点 NED `[-2,-5,0.80]`、设备 9。启用同时插入两段，使用 `/bluerov2/usbl/beacon_info`，另有标记话题。当前 1.6 核心使用 `simple_usbl` 注册既有距离及角度噪声模型，和另一个要求 `frequency`、`baseline` 的 `usbl` 类型不同。依据本机 `SimpleUSBL.cpp` 与 `RealUSBL.cpp` 的 `GetConstructInfo` 和工厂注册，位置和测量参数不变，不是实机标定数据。[DVL、USBL 分别启用短测](../../evidence/phase1/sensor-reservation-smoke-20261208/README.md)
- `wake_xml` 默认可以留空。使用修正后 1.6 桥时可插入 `wake_pushes.xml`（六个原生 Push），不改变 8 元 PWM 顺序。六路 `/stage1/wake/{Fx,Fy,Fz}_{plus,minus}` 输入单位 N。左右成对，合力和差分力矩分别作用于本体。每路 `±40 N` 限幅和 `0.3 s` 看门狗仅为注入通道保护规格，不是已经标定的自扰参数。锚点是本体坐标原点附近，不应当作实测质心。未经修正的 1.6 bridge 出现 Push 时不可发送分组 PWM，故旧桥冒烟时保持 `wake_xml` 为空。

## 模型和话题约定

| 内容 | 原值与近海模板 | 来源 / 口径 |
| --- | --- | --- |
| 机器人几何 | 继承阶段 0 已验证的 compound 几何、质量定义、8 个旋桨网格、尺寸、方向和局部变换 | 仓库 `src/underwater_inspection/scenarios/robot.scn`。1.6 的 OBJ 加载器拒绝旧旋桨资产中不存在的外部材质文件，故从已锁定的 `stonefish_description/data/robots/bluerov2/meshes/{ccw,cw}.obj` 拷贝几何，只删每个文件的 `mtllib` 与 `usemtl` 各一行，顶点、面、法线等其余字节不变，外观仍用场景的 `look`。不把 1.3 的刚体质量日志冒充 1.6 的实测。 |
| 1.6 推进器 XML | 旧 `specs thrust_coeff/torque_coeff/max_rpm` 改为 `normalized_setpoint=true`、上限 376.991 rad/s（旧 3600 RPM）、`mechanical_pi` 与 `fluid_dynamics` | [1.6 Thruster 实装](https://github.com/patrykcieslak/stonefish/blob/e296941d93939f5a37bea6d7483da18b38f5be30/Library/src/actuators/Thruster.cpp)；采用原 1.3 积分式的隐含转动惯量 1 与 PI 参数 8、3、2 作为迁移初值，不等于 1.6 动力学响应验收。转矩系数保留 0.016。 |
| 正/反推系数 | 0.167 / 0.13042 | 旧前向 0.167 保留，反向按 16 V 下前后推力 5.25 / 4.10 kgf 的比值换算，**为仿真初值**，不把产品额定推力或数学换算冒充当前模型饱和实测。以 3600 RPM、静水和模型密度估算每台约 20.7/16.2 N，实测证据另录。[T200 厂商规格](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/#specification) |
| 水体及水流 | 原场景 `water` 密度、温度、经纬度保留；Jerlov 和水流改为外部参数。流场允许运行时写入 `/stage1/current/velocity`（`geometry_msgs/msg/Vector3`） | [1.6 环境文档](https://github.com/patrykcieslak/stonefish/blob/e296941d93939f5a37bea6d7483da18b38f5be30/docs/environment.rst)；本机 bridge `ROS2ScenarioParser.cpp::ParseVelocityField`。B0 必须给 0，不沿用 1.3 场景中的 +Y 0.1。 |
| 海底 | 30 m × 18 m。121 × 73、16 位单通道 PNG，间距 0.25 m、高差比例 1.2 m；可重建脚本 `generate_heightmap.py`。停靠标记按新海底调整到 z=5.3 m。 | [1.6 地形文档](https://github.com/patrykcieslak/stonefish/blob/e296941d93939f5a37bea6d7483da18b38f5be30/docs/environment.rst#terrain)；使用原 `sand` look，以高地图表现合成近海地貌，不代表实采测深。 |
| 面板、管路及障碍 | 保留巡检面板、阀门、管路、立柱与箱体。可移障占位新增 PWL 盒体，关闭时停泊在走廊外 | [1.6 Animated body](https://github.com/patrykcieslak/stonefish/blob/e296941d93939f5a37bea6d7483da18b38f5be30/docs/animated.rst)。开启动线是可复现配置，不是现场测量。 |
| 双目 | /bluerov2/stereo/{left,right}/image_color；各有 /camera_info。默认 640×480，可选 1280×720；每眼 10 Hz、基线 0.12 m、水平 FOV 75°，`stereo_group="inspection"` | 原基线和 1.6 `ParseSensor` 的 COLOR_CAMERA 分支，本地组采样补丁确保在系统时钟模式下两眼同绘图快照后发布。频率、同步差、内参取实测。 |
| 原始 IMU | /bluerov2/imu，名义 50 Hz，原始单实例，保留原噪声初值 | 原基线 50 Hz `imu`；删除与之重名的 20 Hz `imu_filter`。没有融合 INS 输入。1.6 的 INS 设备类未注册 XML factory，近海模板不实例化此选项。 |
| 水压 | /bluerov2/pressure，`sensor_msgs/msg/FluidPressure`，名义 10 Hz。保留 20 Pa 噪声初值 | 原场景 10 Hz 单实例，移除 5 Hz 重名实例。`ROS2Interface.cpp::PublishPressure` 直接把压力样本复制到 `fluid_pressure`，原始单位 Pa，水面参考及真机 Bar30 校准待验证。 |
| 机械声呐 | /bluerov2/msis/{last_beam,image,display}。初值 0.9° 步进、2°×25°、起止 -180°/+180°、0.75–20 m、500 个距离 bin、20 Hz 名义逐束。顶侧安装点 `[0.25,0,-0.18]`、原前向声呐轴向。 | [1.6 MSIS 文档](https://github.com/patrykcieslak/stonefish/blob/e296941d93939f5a37bea6d7483da18b38f5be30/docs/sensors.rst#mechanical-scanning-imaging-sonar-msis)；[Ping360 厂商规格](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/)。原尺寸 / 步进来源厂规格，探测范围、20 Hz、安装、噪声和增益是待实采标定的场景配置。名义 400 步 / 圈，必须以实测覆盖和周期为准。 |
| 真值 / 控制 | /bluerov2/odometry（100 Hz 真值，不进估计器）、/bluerov2/setpoint/pwm（8 路）、/bluerov2/thrusters_state、base_link TF | 1.6 bridge `ParseRobot`，规范为 `ros_base_link_transform` 单数。1.6 `ThrusterState.setpoint` 是物理单位 rad/s，不是归一化 PWM。无 GPS sensor。 |

**逐束格式**：1.6 bridge 在 `MSISScanReady` 中将当前束作为一帧 `sensor_msgs/msg/LaserScan` 送出。单束 `angle_min = angle_max`、`angle_increment = 0`，`ranges` 为对应距离 bin（远至近），`intensities` 为该束的距离回波，因此不能把 `ranges` 误作 “测到了 500 个独立方向”，也不能把回波为零与有效近距目标混淆。默认 `header.stamp` 是桥的发布时刻，不代表采样时刻。以桥源码和实际记录为准。

运行入口可将 `display` 切到单独的 5 Hz CPU 俯视预览。它不改变场景 XML 的 MSIS 声学配置或原始话题，显示插值和原生 GPU 图可能略有差别，定位和后处理仍用原始回波。

**缩小范围并不等同于完整复现真机。** 未实测的帧率、噪声、曝光、压力零点、声呐扫描周期、T4 可辨识距离，不写成验收通过。

## 双桥墩表面

新建场景同时包含两种桥墩。主柱使用 Rob Tuytel 的 [Concrete Moss](https://polyhaven.com/a/concrete_moss)，用风化纹理模拟老化附着层。侧柱使用同一作者的 [Concrete](https://polyhaven.com/a/concrete)。四个原始 2K JPG 文件为 Poly Haven 的 [CC0 资产](https://polyhaven.com/license)，分别提供漫反射和 OpenGL 法线。由渲染器复制到每个运行快照，Stonefish 圆柱侧面沿周向和高度各展开一次。

表面外观是近似模拟，纹理尺度随柱面展开。未改变柱径、碰撞体或声学反射参数。法线细节不产生独立几何，不能用于验证声呐识别附着物。定点双目复核见[双柱实录](../../evidence/phase3/dual-piers-20261212/README.md)。
