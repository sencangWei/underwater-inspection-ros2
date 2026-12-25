# 水下机器人自主巡检 · ROS 2 / Stonefish

> **当前水下 SLAM 工作站交接**　[第 175 轮安装、容器启动和验收](docs/runbooks/handoff-175.md)。
> Ubuntu 24.04 x86_64 可保留主机系统。请使用 feat/stage3-live-b0 分支和配套私有运行包。

## 早期基础演示

基于 [HERO Lab Stonefish](https://github.com/HERO-Lab-POSTECH/stonefish_sim) 的个人水下自主巡检项目。BlueROV2 在真实水动力仿真中绕开立柱和箱体，通过实际相机图像发现巡检面板，视觉伺服接近、稳定观察，最后返回起点。

该版本是可复现的工程基线：已知场地 A* 规划、HSV 几何标记识别、PID 位姿控制、实际推进器分配和水流扰动。导航状态来自仿真真值里程计；没有宣称实现水下 SLAM、未知障碍探索、学习策略、机械臂操作或实机迁移。

## 项目完整性

仓库已公开，包含任务源码、场景与配置、构建/运行/录制脚本、测试、上游修改补丁、最终Demo、原始录像、截图与复盘日志。上游代码通过`.gitmodules`锁定版本，使用下方`--recurse-submodules`完整下载；构建脚本会应用已提交的上游补丁。编译产物与依赖缓存不入库，按脚本重新生成。

## 环境与运行

Ubuntu 22.04、ROS 2 Humble、OpenGL 4.3+、Python 3.10。开发验证机器为 RTX 5090 D。请克隆到 **ASCII 路径**，ROS Humble 的消息生成器不能正确读取中文构建路径。

```bash
cd ~
git clone --recurse-submodules https://github.com/sencangWei/underwater-inspection-ros2.git
cd underwater-inspection-ros2
bash scripts/build.sh
source scripts/env.sh
python3 scripts/run_demo.py --output evidence/my-run --record-window
python3 scripts/compose_demo.py evidence/my-run --output demo/my-run.mp4
```

`scripts/env.sh` 使用系统 Python/NumPy，设置独立 ROS_DOMAIN_ID=73，并选择 NVIDIA OpenGL；不会修改全局 Python 包。GLM 固定版本安装到 `.local`，Stonefish 使用用户目录安装前缀。原生依赖需要事先安装：

```bash
sudo apt install build-essential cmake libsdl2-dev libfreetype6-dev libopengl-dev \
  python3-colcon-common-extensions python3-opencv python3-scipy \
  python3-transforms3d python3-yaml python3-pytest python3-matplotlib \
  ros-humble-desktop ros-humble-pcl-conversions ros-humble-pcl-ros \
  ros-humble-cv-bridge ros-humble-image-transport
```

本仓库锁定上游核心 `eb258a83e25888a091105b8c4d77b962732f880a`（1.3.0）和集成 `8915a77ae6d0c220ee3464993d920b578433271f`。构建脚本应用 `patches/stonefish_runtime.patch`，修复上游退出时 Node 被重复删除的错误；保留上游 GPL 许可证和来源。

构建还会应用 `stonefish_thruster_thread.patch` 和 `stonefish_render_isolation.patch`。仿真推进指令由独立 ROS 回调组接收，只保留最新一组，物理线程读取完整快照。连续 1 秒未收到有效指令，推进设定回零。渲染持有绘制锁时，物理线程跳过画面快照而不等锁。图形窗口和其他 ROS 回调维持原线程。这不改变实机飞控的线程或保护逻辑。

## 任务与证据

场景和任务参数位于 `src/underwater_inspection/config/mission.yaml`。默认起点 NED `(-5,0,2.5)`，面板 `(5.5,0,2.5)`，水流 `(0,0.1,0)` m/s，要求在相机前方约 1.3 m 连续稳定观察 8 秒。

```text
TRANSIT_AVOID_OBSTACLES → SEARCH_PANEL → VISUAL_APPROACH
    → INSPECT_HOLD → RETURN_HOME → COMPLETE
```

每次运行生成阶段事件、10 Hz 控制日志、相机帧时间戳、实际传感器视频、截图、巡检原图与 summary.json；失败也保留原因和日志。显示窗口由独立 viewer 进程负责，避免 GUI 阻塞控制任务。

时间：上游没有 `/clock` 发布器，传感器时间戳使用 ROS 系统时间。本版各控制节点统一系统时间，报告使用 wall seconds，视频按真实帧时间戳对齐。

## 已完成的真实演示

[播放/下载82秒Demo](demo/underwater-inspection-demo.mp4) · [验证结果](docs/legacy/验证结果.md) · [完整复盘](docs/legacy/复盘.md) · [远端恢复验证](docs/legacy/远端恢复验证.md)

![实际视觉巡检与水下仿真](demo/02-inspection.png)

最终run08约79.70秒完成全流程，在0.10m/s横向水流下稳定巡检8秒并返航；无接触，最小障碍净间距0.283m，视觉测距RMSE0.043m，返航误差0.250m。4次短暂传感器停顿后均恢复继续。前一轮run07也完整成功；这些结果属于当前固定场地基线，未进行跨场景成功率评测。

![记录的轨迹与视觉距离](evidence/run08/trajectory-and-range.png)

完整日志与CSV见`evidence/`；最终两路原始录像保留在`evidence/run08/`，可重做时间戳同步合成。每次运行目录非空则拒绝覆盖。故障、原因与修复见[复盘](docs/legacy/复盘.md)，上游比较见[上游选择](docs/legacy/上游选择.md)。

## 基础检查

```bash
source scripts/env.sh
python3 -m pytest -q src/underwater_inspection/test
python3 scripts/verify_delivery.py evidence/run08
```

测试检查绕障路线整段安全间距、阻塞起点拒绝、背景排除/图像测距，并使用实际水下 RGB 帧验证黄色面板因光吸收变绿后仍可识别。

## 后续研究方向

1. 用 DVL/IMU/深度融合替代真值定位，并比较漂移和任务成功率。
2. 声呐在线障碍检测与重新规划，加入未知障碍和传感器掉帧恢复。
3. 利用本项目记录的感知/动作数据训练局部接近策略，与当前视觉伺服基线比较；逐步加入随机水流与能见度测试。
4. 巡检成功后扩展浮动平台机械臂的触碰/阀门操作。
