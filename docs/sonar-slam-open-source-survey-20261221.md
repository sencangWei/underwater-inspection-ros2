# 声纳 SLAM 开源方案与近期论文适用性调研（2026-12-21）

## 结论先行

- 当前宽域长路线的主要问题仍然是漂移，尤其是 VIO 航向漂移（约 0.8°）和位置漂移；先处理漂移，再重跑新布局的建图 → safe-union → 动态导航闭环。
- 全扫描几何因子目前不宜继续在 SVIn2 内部用“局部滑动地图 + 强点-线权重”硬调；应改用关键帧/固定滞后姿态图、稳健回环和声纳-惯性紧耦合方案。
- 最适合直接借鉴的开源项目：SpokeSLAM（MIT，Python，姿态图/稳健回环设计）、jake3991/sonar-SLAM（BlueROV/成像声纳/GTSAM 姿态图，最接近本平台）、DISO（直接成像声纳里程计，避免地图形状偏置）、Fast-ISIO（声纳-惯性因子与扇区匹配）；side-scan 项目可作为 Omni 侧扫后续参考。

## 开源项目

| 项目 | 链接/许可 | 与本项目关系 | 可借鉴点 | 主要限制 |
|---|---|---|---|---|
| SpokeSLAM | https://github.com/Cosys-Lab/SpokeSLAM ，MIT，Python | 原始极坐标辐条、逐辐条时间戳的船载雷达 SLAM | 固定滞后平滑器、逐辐条运动补偿、稠密极坐标 warping、方位剖面互相关求偏航、回环地点识别/配准、带 link group 的稳健姿态图（`batslam`） | 针对旋转雷达，单圈约 2 s；我们的 Echo 是电子多波束同时成像，Stonefish 整帧只有一个时间戳，逐辐条补偿目前不能直接照搬 |
| sonar-SLAM / BRUCE-SLAM | https://github.com/jake3991/sonar-SLAM ，311 stars | BlueROV + Oculus 成像声纳 + DVL + IMU，固定深度 3DOF 姿态 SLAM | 声纳图像转平面点云、ICP 扫描匹配、GTSAM/iSAM2 因子图与回环；与本项目 BlueROV + Echo 水平扇面最接近 | ROS1 Noetic；依赖 DVL；Python/C++ 旧栈，需要移植到 ROS2/现有 Ceres 或独立姿态图服务 |
| DISO | https://github.com/SenseRoboticsLab/DISO ，GPLv3，ROS1 | 直接成像声纳里程计（ICRA 2024） | 直接最小化声纳强度误差而非拟合局部地图平面；多帧窗口优化、声学强度外点剔除；适合 Echo 极坐标图像 | GPLv3（商用要注意）；ROS1；偏短时里程计，需要接入回环/姿态图 |
| Fast-ISIO | https://github.com/StarTeardrop/Fast-ISIO ，C++/GTSAM/ROS1 | 声纳-惯性里程计（TIE 2025） | 声纳图像与 IMU 紧耦合、预积分、几何线性投影（GLP）与扇区匹配；适合改造为 SVIn2 的声纳/惯性因子参考 | ROS1 Noetic；代码较新、资料少，需要适配我们的传感器模型 |
| acoustic_slam / diasss | https://github.com/halajun/acoustic_slam ，https://github.com/halajun/diasss | 侧扫声纳子帧稠密 SLAM、GTSAM | 侧扫条带配准、子帧与回环、海床重建；后续 Omni 侧扫 3D 建图可参考 | GPLv3；侧扫条带模型与当前两个竖直扇面不同 |
| awesome-sonar-slam | https://github.com/qsq555/awesome-sonar-slam | 声纳 SLAM 索引 | FLS/MSIS/3D/SSS/MBES 分类、论文与 GitHub 汇总，持续调研入口 | 仅索引，不是代码 |
| DRACo-SLAM | https://github.com/jake3991/DRACo-SLAM | sonar-SLAM 多机扩展 | 单机声纳 SLAM 结构可参考 | 多机通信不是当前需求 |
| RUSSO | https://github.com/CLASS-Lab/RUSSO | 声纳+双目+IMU 抗视觉退化 | 选题最贴近（声纳补偿视觉退化），但目前 README “coming soon”，无可用代码 | 暂无代码 |
| Cartographer / SLAM Toolbox | https://github.com/cartographer-project/cartographer | 2D 激光 SLAM，可作为 Echo 120° 扇面的外部 2D 网格/回环后端备选 | 子图、回环、鲁棒优化；可接 LaserScan + 里程计 | 假设水平 2D 激光、完整视场；Echo 只有 120° 且 3D 姿态/深度需投影，集成成本高 |

## 对当前漂移和 Echo 全扫描几何因子的建议

1. 不再用 `echo-scan` 当前实现做在线主因子：局部地图由同一漂移轨迹生成，强点-线因子会把位姿拉向自洽错误地图；Huber 解决不了系统偏置。
2. 参考 SpokeSLAM 的架构，优先做“关键帧 + 固定滞后/全局姿态图”：SVIn2 里程计作为先验边，Echo 关键帧之间用稳健扫描配准（DISO/sonar-SLAM 风格）作为相对约束，回环用地点识别/配准并用分组外点剔除（batslam 思路）。
3. 航向漂移（实测约 0.8°）应单独约束：SpokeSLAM 用方位剖面循环互相关估计偏航，可用来约束 Echo 扇面旋转；也可借鉴在线罗盘偏置估计处理 IMU 偏航偏置。
4. 逐辐条运动补偿当前不是瓶颈：Echo 是电子同时成像；只有换旋转声纳/真实扫描延迟传感器时才需要逐辐条时间补偿。
5. 先离线在 `underbody_01` 录包上验证姿态图方案（含航向约束和回环），再接入在线 map→odom 修正；不要在未验证前替换 RTAB/SVIn2 默认链路。

## 用户给的其他图片

- **不确定性引导路径规划（MCTS 奖励含预测协方差）**：对应我们已有的离线原型 `stage3/uncertainty_guided_planning.py`；真实地图上长度 +0.87%、感知特征分数 +39.3%、最终水平标准差 -6.68%；合成双走廊长度 +4.78%、最终标准差 -50.78%。它能主动靠近特征丰富结构，适合作为“视觉特征不足/跟踪丢失”的缓解手段；但当前是离线 A* + 2D EKF 代理，需要接入在线 Nav2 代价或自建 MCTS/采样规划器。建议在漂移姿态图完成后接入，作为路线层鲁棒性增强，不替代定位后端。
- **Nvblox（Isaac ROS GPU TSDF/ESDF）**：适合 Jetson/GPU 上把深度图实时融成 ESDF，用于局部 3D 避障与动态规划；但注意回环修正后不会重建已融合 TSDF，示例把建图坐标系钉在连续 odom 上。它不解决漂移，不能替代姿态图；当前 B0 在 WSL2 + OctoMap/Nav2 下可用，Nvblox 作为后续 Jetson 部署/局部 ESDF 升级项。
- **自适应 LOS + 指数终端滑模轨迹跟踪**：针对欠驱动无人船在有流扰动下航向/轨迹跟踪，适合改进 stage4/控制器；我们的 ROVSYS 测试显示 0.50 m/s 水流默认合同会 `brake_timeout`，提高平移 Kp 后通过；可将自适应视线法/滑模控制作为后续控制加强，与定位漂移无直接关系。
- **PGFDet（极坐标域融合水下 RGB 与声纳）**：从原始极坐标声纳和 RGB 做目标检测，对浑浊水/双视角退化有增益；适合后续目标检测/感知融合，不直接解决 SLAM 漂移；可在 Omni/Echo 目标级关联阶段借鉴。
