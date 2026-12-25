# 当前仓库文件分类清单（迁移基线）

统计时间：2026-12-21。目录结构以当前分支为准。

## 顶层

- `src/underwater_inspection/`：早期 ROS 2 demo 包，保留为 legacy baseline。
- `stage1/`：84 个文件；仿真桥、场景、相机/声纳驱动、环境脚本、少量测试。
- `stage2/`：68 个文件；SVIn2/声纳/IMU/压力接口、反馈合同、补丁与测试。
- `stage3/`：434 个文件；建图、点云、Nav2、声纳、审计、探针、评分、测试混合。
- `stage4/`：82 个文件；hold/控制/动力分配相关代码、审计、探针和测试混合。
- `scripts/`：构建与旧 `handoff` 脚本。
- `patches/`、`stage1/bridge/patches/`、`stage2/patches/`：Stonefish/OKVIS 补丁分散。
- `docs/`：设计、交接、实验、复盘、论文调研混合。
- `evidence/`：运行产物；大 raw 录包不入库，当前保留 3 个原始录包和 `local-b0`。

## 迁移时优先外移的非运行时文件

- `audit_*.py`
- `build_*probe*.py` / `build_*candidate*.py`
- `score_*.py` / `compare_*.py`
- `plot_*.py` / `render_*.py`
- `export_*.py`
- `replay_*.py` / `run_*replay*.py`
- `stage*/tests/` 下的测试与夹具

## 迁移时优先保留为运行时的领域

- 传感器布局/解码/安装几何：`sonar_hardware.py`、FLS 图像解码、相机/IMU/压力接口；
- 反馈与估计：`feedback_contract.py`、`covariance_calibration.py`、SVIn2 配置与因子；
- 建图：点云/FLS/Omni 融合、RTAB/OctoMap、planning volume；
- 规划：Nav2 replanner、路线、硬走廊、动态 slab；
- 控制：pilot、hold、approach guard、推进器分配；
- bringup：Stonefish 启动与容器/环境组合。

## 已知高耦合点

- 很多脚本以 `stage3/xxx.py` 直接运行并依赖工作目录；
- `sys.path` / `ROOT` / `.local/...` / `evidence/...` 路径硬编码；
- 测试直接 import `stage3` 模块；
- native build 脚本依赖固定 acceptance source 与 `.local` 构建目录；
- Docker 运行命令和 `scripts/handoff` 依赖旧目录名。

迁移时保留旧入口薄包装，不直接移动 native 构建链。
