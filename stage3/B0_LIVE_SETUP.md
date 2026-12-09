# B0 实时建图源码同步与依赖

本分支同步源码、配置和复现入口。云端未部署或验证，不把干净 clone 当作已经能直接运行。同步两端时，先核对同一个 Git 提交 SHA，再核对估计器、仿真版本与依赖。

- 本机系统是 Ubuntu 22.04 / ROS 2 Humble。项目控制与描述包需要位于仓库的 install/。场景在 stage1。
- Stonefish 核心固定 e296941d93939f5a37bea6d7483da18b38f5be30，集成固定 96f0cbb 开头的 [stonefish_ros2](https://github.com/patrykcieslak/stonefish_ros2) 版本。完整校验和构建入口见 [Stage 1 build](../stage1/bridge/build.sh) 和 [Stage 2 源时钟](../stage2/build_sample_clock.sh)。不要用根目录旧版 1.3 模拟器混跑。
- SVIn 使用 [ad23a533](https://github.com/AutonomousFieldRoboticsLab/SVIn/tree/ad23a533a438c997d5267ccb6c338198b8af95b9)。在独立干净的固定提交 checkout 中执行 `stage2/prepare_humble_svin_source.sh .local/stage2-svin2-main/src/SVIn`。它只准备源码，BRISK 2.0.7（1ef8b42）、METIS、系统头和上游 Ceres 等依赖需已备齐。再参考 [Humble 隔离构建](../evidence/phase2/svin2-main-humble-preflight-20261208/build-isolated.sh) 和 [原生估计器覆盖构建](../evidence/phase2/stage2-acceptance-20261208/build_covariance.sh)。不会从 GitHub 取到本机二进制。
- 本机使用 Humble 的 RTAB-Map ROS 0.23.13、RTAB-Map core 0.23.14、OctoMap Server 2.3.1。运行路径见启动器帮助。统一两端的包版本、相机分辨率、海况和真值隔离，再比较性能。
- 大型录包、本机依赖和历史诊断产物不随代码发布。某些历史实验（例如 Ping360 回放）需要另外持有相应录包与辅助诊断文件。

在两端使用 `git rev-parse HEAD` 核对提交。正式工况另记 SVIn2 二进制 SHA、Stonefish 构建版本和场景快照。全部准备好再上云验证，不把源码同步称为部署完成。
