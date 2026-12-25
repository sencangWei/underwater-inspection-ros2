# B0 命名规范 v1

本规范用于新架构（`src/b0/`、`tests/`、`experiments/`、`tools/`、`docs/`）。旧 `stage1~4` 文件名在迁移前不强制改名，避免破坏现有入口；迁移到新结构时按本规范命名。

## 1. 顶层目录与包名

全部使用小写 `snake_case`：

- `src/b0/`：新的 Python 核心包根目录；
- `src/b0/contracts/`
- `src/b0/localization/`
- `src/b0/mapping/`
- `src/b0/navigation/`
- `src/b0/control/`
- `src/b0/adapters/`
- `src/b0/bringup/`
- `tests/`
- `experiments/`：`audits/`、`probes/`、`evaluation/`、`replays/`
- `tools/`：`build/`、`handoff/`、`dev/`
- `docs/`：`overview/`、`runbooks/`、`experiments/`、`decisions/`、`legacy/`
- `native/`、`third_party/`、`evidence/`、`legacy/`

ROS 2 包名（后续如需拆多个包）使用小写 `snake_case`，以 `b0_` 开头，例如：

- `b0_bringup`
- `b0_localization`
- `b0_mapping`
- `b0_navigation`
- `b0_control`

禁止：空格、中文目录名、大驼峰目录名、无意义缩写。

迁移期现状（2026-12-25）：`tests/b0/`、`tests/stage3/`、`experiments/{audits,probes,replays}/`、`tools/build/`、`configs/sensors/` 已存在；`tools/handoff/`、`tools/dev/`、`experiments/evaluation/`、`docs/{overview,runbooks,decisions,legacy}/` 尚未创建，按迁移阶段逐步建立。`docs/` 分类以 `documentation-standards.md` 为准。

## 2. Python 文件、模块和入口

- 文件/模块名：小写 `snake_case`，用名词或“动词+名词”；
  - `sonar_scan.py`、`sensor_profile.py`、`pose_estimate.py`；
  - `decode_echo_image.py`、`fit_sonar_line.py`。
- 核心算法目录中禁止出现：
  - `audit_*.py`
  - `build_*probe*.py`
  - `score_*.py`
  - `plot_*.py`
  - `test_*.py`
  - `run_*replay*.py`
- 运行入口：
  - ROS 2 节点文件可放包内，命名 `<role>_node.py`，例如 `feedback_contract_node.py`；
  - 非 ROS 的 CLI 入口放 `tools/` 或 `bringup/`，命名 `run_*.py` 或 `build_*.py`；
  - 核心模块内的函数不叫 `run_*`；核心模块暴露纯函数/类，由入口层调用。
- 实验脚本：
  - `audit_<topic>.py`：离线审计；
  - `probe_<topic>.py`：诊断探针；
  - `score_<topic>.py`：评分；
  - `replay_<topic>.py`：离线回放；
  - 全部放 `experiments/`，文件头写：用途、输入、输出、是否仍维护。
- 测试文件：
  - `tests/<layer>/test_<module>.py`；
  - 迁移期旧 stage3 测试暂存 `tests/stage3/`（只减不增，不新增测试）；`tests/b0/` 放新架构契约/适配器测试；
  - fixture 放 `tests/fixtures/`；
  - 集成测试放 `tests/integration/`；
  - 测试不能放在 `contracts/localization/mapping/navigation/control` 算法目录内（ROS 2 包自身的标准 `test/` 除外）。
- 禁止在核心包内使用 `stage1`、`stage2`、`stage3`、`stage4` 作为新模块名；阶段概念只存在于文档/旧兼容层。

## 3. 代码符号命名

- 类/类型：`PascalCase`，例如 `SonarScan`、`EchoRangeFactorPlugin`；
- 函数/方法/变量：`snake_case`，函数用动词开头：
  - `decode_echo_scan`、`fit_plane`、`transform_to_body`；
- 常量：`UPPER_SNAKE_CASE`，例如 `FEEDBACK_MAX_AGE_NS`、`DEFAULT_CLEARANCE_M`；
- 枚举：类名 `PascalCase`，成员 `UPPER_SNAKE_CASE`；
- 私有实现：前缀 `_`；
- 布尔值：`is_`、`has_`、`enable_` 等。

接口后缀约定：

- `*Profile`：传感器/配置描述，例如 `EchoProfile`、`OmniScanProfile`；
- `*Observation` / `*Scan` / `*Sample`：数据对象；
- `*Port`：核心层定义的抽象端口（如 `SonarObservationPort`）；
- `*Adapter`：适配器实现（如 `StonefishEchoAdapter`、`Ros2EchoAdapter`）；
- `*Backend`：算法后端（如 `OctoMapBackend`、`Nav2PlannerBackend`）；
- `*Plugin`：可插拔因子/算法插件（如 `EchoRangeFactorPlugin`）；
- `*Node`：ROS 2 节点；
- `*Config`：配置 dataclass。

## 4. 物理量、时间与坐标命名

变量/字段带单位后缀，避免歧义：

- 长度：`_m`、`_cm`（尽量用 SI，`_m`）；
- 速度：`_mps`；
- 角度：`_rad`、`_deg`；
- 时间戳：`stamp_ns`（整数纳秒）；持续时间：`_ms` / `_s` / `_ns`；
- 频率：`_hz`；
- 方差/标准差：`variance_`、`std_` 前缀或明确后缀；
- 坐标变换函数：`to_frd`、`to_flu`、`to_ned`、`to_body`；
- 不做无单位或含义不明的 `x`、`v`、`dt` 跨模块字段；局部数学变量可以简短，跨接口字段必须带单位或在类型文档说明。

## 5. ROS 2 topic / node / frame 命名

- 外部仿真/现有话题名（`/bluerov2/...`、`/stage2/...`、`/stage3/...`）在兼容阶段冻结，不直接改名；由 adapter 映射到内部契约。
- 新内部话题统一前缀 `/b0/<domain>/...`，例如：
  - `/b0/sensors/sonar/scan`
  - `/b0/localization/odometry`
  - `/b0/mapping/map_update`
  - `/b0/navigation/path`
- 新节点名：`b0_<role>_<instance>`，例如 `b0_feedback_contract`、`b0_live_cloud`。
- 新坐标系：`b0_map`、`b0_odom`、`b0_base_link_flu`（x 前/y 左/z 上，与 stage3 odometry 同一 FLU 基准；`SonarScan` 的波束方向和 `SensorProfile.mount_xyz_m`/`mount_rpy_rad` 都用这个 frame）、`b0_echo_link`、`b0_omniscan_port_link`、`b0_omniscan_stbd_link`；旧 frame 在兼容层保留映射。
- topic 使用小写 `snake_case`，禁止空格、中文和临时版本后缀（如 `_v2_new_final`）。

## 6. 配置、文档和证据命名

- 配置文件：`configs/<scope>/<name>.yaml`，全部小写 `snake_case`；
- 传感器 profile：`configs/sensors/<sensor>_<profile>.yaml`，例如：
  - `echo_horizontal.yaml`
  - `omniscan3d_dual.yaml`
  - `legacy_msis.yaml`
  - 已落地（2026-12-25）：两套布局在 `configs/sensors/echo_omniscan3d.yaml`、`configs/sensors/legacy.yaml`，由 `b0.adapters.sim_stonefish.sonar_layout_config` 加载；改安装位姿/FOV/量程/频率只改 YAML。新增传感器类型仍需 adapter + 核心消费者去分叉。
- bringup：`configs/bringup/sim_b0.yaml`、`configs/bringup/real_b0.yaml`（由 `b0.bringup.runtime_config.load_bringup` 读取；含 `mode`、`source`、`status`、`default_sonar_profile`、`estimators`）；
- 文档：`docs/<category>/<name>.md`，小写 `snake_case`；日期型实验文档：`YYYYMMDD_<topic>.md`；
- 证据目录：`evidence/<phase>/<run_name>/`，`run_name` 用 `<route>_<purpose>_<sequence>`，例如 `wide_survey_baseline_01`；大录包默认不提交；
- Git 分支：`feat/...`、`fix/...`、`chore/...`、`docs/...`；提交信息：`type(scope): summary`，不添加 AI 归属行。

## 7. 已确认默认值（v1）

- 新核心 Python 包根目录：`src/b0/`；
- 现有 `src/underwater_inspection/` 保留为 legacy baseline，不混入新代码；
- 旧 `stage1~4` 迁移前不强制改名，新代码禁止再向其中添加；
- `evidence/local-b0/` 暂保留（旧 handoff 脚本仍引用）；
- 文档目录分类以 `documentation-standards.md` 为准（`overview/`、`runbooks/`、`experiments/`、`decisions/`、`templates/`、`legacy/`），原 `docs/architecture/` 已于 2026-12-25 并入 `overview/`；
- 旧 stage3 测试过渡目录：`tests/stage3/`（只减不增）。

如后续要调整包名或目录名，先改本文件并记录决策，再动代码。
