# B0 架构分层迁移计划

## 目标

把“换传感器/换仿真/换声纳因子就要改整条流水线”的现状，改成：

- `contracts` 定义稳定接口和数据契约；
- `localization / mapping / navigation / control` 是冻结的算法与业务核心；
- `adapters` 封装仿真、真实传感器、真实/仿真执行器和录包；
- `bringup` 只负责选择配置和组合模块；
- 测试、诊断、评测、实验脚本和运行时代码分开。

依赖方向固定为：

```text
adapters -> contracts <- core
bringup -> adapters + core
tests -> contracts / core / adapters
experiments -> 允许引用以上模块，但运行时不反向引用 experiments
```

## 迁移前基线（2026-12-21 盘点）

- 早期 demo：`src/underwater_inspection/`，保持不动并视作 legacy baseline。
- 当前 B0 运行代码主要在 `stage1~stage4`，文件数量多且职责混杂：
  - `stage3` 约 434 个文件，其中 Python 约 245 个；
  - 混有运行入口、`audit_*`、`build_*probe`、`score_*`、`compare_*`、`plot_*`、`export_*`、replay 和测试；
  - `stage2`、`stage4` 也有同类混合。
- 这些文件在迁移期间先保留，通过薄包装继续运行。

## 当前状态（2026-12-25 更新）

- `src/b0/` 已落地阶段 1–2（骨架 + 契约 + Echo 垂直切片，约 3500 行）：
  - `contracts/`：`SensorProfile`、`SonarScan`、`EchoRangeConfig`、`SonarRangeResidual`；
  - `adapters/sim_stonefish/`：Echo / OmniScan3D 节点；`adapters/ros2/`：scan 编解码、Echo 消费端、Echo 位姿图节点、统一地图 TF 节点；
  - `localization/`：Echo 位姿图、`map_frame_fusion`、`rtab_loop_link`、`factors/echo_range`、`compat/legacy_echo`；
  - `tests/b0/`：15 个测试文件；主链路 runner 已把上述 adapter 节点作为独立进程拉起。
- `mapping/`、`navigation/`、`control/`、`bringup/` 目前只有占位 README，没有代码。
- 生产主链路仍在 `stage3/`、`stage4/`：`stage3/` 168 个 py，`stage4/` 46 个 py；`run_b0_live_opti_acoustic.py` 直接 `import sonar_hardware` 并按 `--sonar-profile` 分支。
- 目录整理：测试 → `tests/stage3/`（152 个 test 文件），36 个 stage3 `audit_*.py` + 10 个 stage4 `audit_*.py` → `experiments/audits/`，16 个探针 → `experiments/probes/`；文档里 11 个文件的 19 处旧路径已同步更新（2026-12-25）；`tools/` 只有 `build/`、文档四分类未做。
- 传感器布局 profile 已配置化（2026-12-25）：`configs/sensors/{echo_omniscan3d,legacy}.yaml` 是唯一数据源，由 `b0.adapters.sim_stonefish.sonar_layout_config` 校验加载，`stage3/sonar_hardware.py` 只负责读写 Stonefish 场景 XML；改安装位姿/FOV/量程/频率只改 YAML（`tests/b0/test_sonar_layout_config.py` 验证）。
  `read_layout`、`fls_profile.recording/validate_topics/validate/prepare` 和 `live_opti_acoustic_cloud.sonar_mount` 都改为遍历 `configs/sensors/*.yaml`，不再写死 Echo/legacy；新增一个 YAML profile 无需改代码即可识别（`test_new_yaml_profile_is_recognised_without_code_change`）。
- 适配器 profile 已绑定 YAML（2026-12-25）：YAML 每个 sensor 新增 `sensor_id`/`scan_topic`；`echo_profile()` / `omni_profile()` 由 `sonar_layout_config.sensor_profile()` 构造，`echo_node` 默认 scan topic 从 YAML 读取；改 YAML 的 mount/FOV 会同步到 adapter（`test_adapters_build_profiles_from_yaml`）。
- 坐标系约定统一为 body FLU（x 前 / y 左 / z 上，与 stage3 odometry 同基准）：`SensorProfile`/`SonarScan` 注释、`BODY_FRAME_ID=b0_base_link_flu` 与 adapter 同步；旧的 `b0_base_link_frd` 命名删除。
- 云节点消费扫描的边界校验：`scan_matches_spec()` 逐项比对 sensor_id / frame_id / beams / bins / FOV / 量程 / mount（位置+旋转矩阵），不匹配计入 `*_profile_rejected` 并丢弃；前向 FLS 与 Omni 共用 `scan_body_points()`。
- 云节点新增 `--scan-topics`：所有 layout 传感器改订阅 YAML 里的 `scan_topic`（Omni 走 `omni_scan()` 校验后入 pending）；`--echo-scan-topic` 保留兼容；默认仍是 raw Image 路径，runner 未切默认。
- 黄金等价测试 `tests/b0/test_sonar_scan_equivalence.py`：同一帧 Image 走 image 路径与 adapter→SonarScan→ROS 往返路径，body 点云在 1e-4 m 内一致（Echo + Omni port/stbd），并验证 profile 不匹配被拒绝。
- runner 的 sonar-profile 名字分支已拆（2026-12-25）：YAML 增加 `capabilities`（`legacy`: `native_fls_orbit`；`echo_omniscan3d`: `svini2_sonar_factors`）；`profile_for_capability()` 按能力选 profile，`resolve_global_map_backend` / omni 扫描合并校验 / 原生 sonar 因子 / IMU 传播 / 场景安装速率 / mount 说明全部按能力或 layout 判断，runner 内不再比较 profile 名字字符串。
- bringup 配置化（2026-12-25，部分完成）：新增 `configs/bringup/sim_b0.yaml`（`status: active`，含默认声纳 profile 与三个原生估计器二进制路径）和 `configs/bringup/real_b0.yaml`（`status: planned`，硬件 adapter 未实现）；`src/b0/bringup/runtime_config.py` 提供 `load_bringup()` / `BringupConfig.estimator()` / `require_runnable()`；runner 新增 `--bringup`（默认 `sim_b0`），`--sonar-profile` 默认值取自 bringup，三个 `.local/.../okvis_node` 硬编码路径改为读 bringup；非 `stonefish` 或 `planned` 的 bringup 会被 runner 拒绝（`real_b0` 目前只是占位）。
- 仍待做：真实硬件的 adapters（real bringup 的实际组合）、mapping/navigation/control 迁移。
- 核心层依赖守卫已加：`tests/b0/test_architecture_dependencies.py` 静态检查 `contracts/localization/mapping/navigation/control` 不 import `b0.adapters`、`b0.bringup`、`stage1~4`、`sonar_hardware`、`rclpy` 等。
- mapping/navigation 首块迁移（2026-12-25）：`stage4/volume_planner.py`（`Volume`/`CertifiedSpace`/`FixedDepthSpace`/`EndpointSpace`）与 `stage4/pipe_underpass.py` 的网格 A*/线段几何 → `src/b0/mapping/{volume,grid_astar}.py`；`stage4/planner3d.py`（`Planner3D`）与 `stage3/slab_filter.py`（动态 slab 投影/过滤/时间确认）→ `src/b0/navigation/{planner3d,slab_filter}.py`（planner3d 依赖 `b0.mapping.volume`）；旧路径保留薄 re-export 兼容层；核心测试 `tests/b0/test_planning_core.py`，`stage4/tests` 相关 61 项与主测试 975 passed（2 个既有失败不变）。
- control 首块迁移（2026-12-25）：`stage4/{station_hold,horizontal_dob,approach_speed_guard,rolling_motion}.py` → `src/b0/control/`（纯 Python/NumPy，无 ROS/仿真依赖）；旧路径保留薄 re-export；核心测试 `tests/b0/test_control_core.py`（直接测 `approach_speed_limit`、运动限制/wrench、braking 辅助、`HorizontalDOB` 边界），stage4 control 测试 120 项 + 新核心 5 项通过；pilot 仍在 stage3（推进器分配为独立 ROS 包 `stonefish_thruster_manager`，不在迁移范围）。
- mapping 云核心 / navigation 节点迁移（2026-12-25）：`stage3/live_opti_acoustic_cloud.py` 的纯函数（`fan_directions`/`fls_peaks`/`decode_fls`/`pose_values`/`pose_at`/`downsample_into`/`scan_body_points`/`scan_matches_spec`）→ `src/b0/mapping/sonar_cloud.py`（核心不再依赖 `sonar_hardware`，旧 legacy 默认参数保留在 stage3 包装）；Nav2 replanner ROS 节点 `stage3/live_nav2_replanner.py` → `src/b0/adapters/ros2/nav2_replanner_node.py`（改用 `b0.mapping.volume`/`b0.navigation.{planner3d,slab_filter}`，仓库根改 `parents[4]`），stage3 留薄 shim；测试 `tests/b0/test_sonar_cloud_core.py`。
- mapping 融合核心迁移（2026-12-25）：`stage3/fls_free.py`（FLS 自由空间）→ `src/b0/mapping/fls_free.py`；`fuse_fls_free_space.py` / `fuse_omniscan3d_volume.py` / `fuse_multi_run_volume.py` 的纯融合逻辑（bag 读取、图像抽取、无回波限幅、TF 查询、自由空间雕刻、union/evaluate、占据点配准 `find_shift`）→ `src/b0/mapping/fusion.py`；三个 stage3 `fuse_*` CLI 保留为薄入口并调用核心；测试 `tests/b0/test_mapping_fusion.py`。离线导出工具 `export_*.py`（4 个）已迁 `tools/export/`（2026-12-25），调用方（`stage3/{run_native_3d_plan,project_guarded_native_b0,guarded_native_series}.py`、`experiments/{audits,probes}`、`tests/stage3/test_export_*`）已更新路径；C++ 导出辅助源码仍在 `stage3/export_octomap_*.cpp`。
- pilot 节点 canonical 源迁移（2026-12-25）：phase2 冻结快照 `evidence/phase2/.../pilot.py` 的 canonical 副本放入 `src/b0/adapters/ros2/pilot.py`（字节一致；ROS 依赖节点放 adapters，不污染 `b0.control` 核心）；`contour_survey_reference`/`contour_multiview_reference` 改为从 `src/b0/adapters/ros2` 做 `import pilot`，`live_opti_acoustic_survey_reference` 的字节校验/补丁源改用 canonical（兼容 stage2 快照副本）；测试 `tests/b0/test_control_pilot.py`，补丁测试改读 canonical 源。
- 阶段 4/5 收尾（2026-12-25）：`contracts.CONTRACTS_VERSION="1.0"`；新增 `tests/b0/test_core_regression.py`（跨层冒烟）；docs 四分类完成（`overview/runbooks/experiments/decisions/templates/legacy`，ADR `decisions/0001-docs-taxonomy.md`、`decisions/0002-sensor-layout-yaml.md`），`architecture/` 并入 `overview/`，根 README/evidence 链接同步。
- 离线评分/画图工具归位（2026-12-25）：`stage3/score_*.py`（13）→ `tools/score/`、`stage3/plot_*.py`（4）→ `tools/plot/`；迁入脚本顶部统一 bootstrap（`stage3`/`stage4`/`src`/`experiments`/`tools`）；外部 import 方（stage3 脚本、`experiments/audits`、evidence 回放脚本）、`tests/stage3/conftest.py` 与文档命令同步更新。

## 换传感器只换配置：验收定义

以下四条同时满足才算“换传感器只换配置”：

1. 新增传感器 = 在 `configs/sensors/<sensor>_<profile>.yaml` 增加 profile + 在 `adapters/` 增加或复用适配器；`contracts/localization/mapping/navigation/control` 零修改。
2. 已有传感器改安装位置/FOV/量程/频率 = 只改 YAML profile，不改 Python。
3. 仿真 ↔ 实机（或换仿真器）= 只改 `bringup` 配置与 `adapters/`。
4. 用测试证明：核心层 import 检查（不得 import `adapters`、`stage*`、仿真器）+ golden replay / 回归测试通过。

当前差距：第 2 条已满足（改安装位姿/FOV/量程/频率只改 `configs/sensors/*.yaml`，adapter 的 `SensorProfile` 自动跟随）；第 1 条大部分满足（同类型 Stonefish FLS 新增 profile 只是 YAML：识别/录制校验/场景读取/adapter profile/runner 能力判断均不再改代码；云节点 `--scan-topics` 可按 layout 订阅所有传感器的 `SonarScan`；但新增不同种类传感器仍要写 adapter，原生估计器二进制路径仍写死在 runner）；第 3 条部分满足（bringup 配置骨架与模拟器侧已就位：换 bringup YAML 可改 `mode`/`source`/默认传感器 profile/估计器二进制路径；但 real 硬件 adapter 未实现，`real_b0` 为 planned 占位，仿真↔实机还做不到只改配置）；第 4 条已有 `contracts` + Echo golden replay + 核心层 import 检查 + image/scan 黄金等价测试。

## 补充操作规则（2026-12-25）

- 搬目录/重构：一个提交只做一件事；提交前跑全量测试，不把修复留到下一个提交。
- 同步更新所有引用：文档、脚本（`scripts/`、`.local/`）、测试、`evidence/` 里被引用的命令路径；用 `git grep` 查旧路径为零再提交。
- 改文件前先备份到 `.local/backups/<主题>/`。
- 规则冲突时：先写的标准优先（文档目录以 `documentation-standards.md` 为准）；要改规则先改规则文档并记录决策。
- 新功能/新模块只进 `src/b0/`（迁移完成后）；`stage3/`、`stage4/` 根目录只减不增。

## 进度（2026-12-25）

| 步骤 | 状态 | 证据 / 备注 |
|---|---|---|
| 0 基线/文档/清单 | 完成 | `migration-plan.md`、`naming-conventions.md`、`documentation-standards.md`、`dependency-inventory.md` |
| 1 骨架与 contracts | 完成 | `src/b0/contracts/`；`tests/b0/test_contracts.py` |
| 2 Echo 垂直切片 | 完成（参考实现） | `docs/overview/echo_vertical_slice.md`；golden replay 一致；尚未替换在线链路 |
| 3 按领域迁移 | 完成（核心层） | localization、mapping（volume/grid_astar/sonar_cloud/fls_free/fusion）、navigation（Planner3D/slab_filter + replanner 节点）、control（station_hold/horizontal_dob/approach_speed_guard/rolling_motion + canonical pilot 节点）、adapters、bringup(sim) 均已迁入 `src/b0/`；`stage3` 旧入口按设计保留薄 shim；`export_*` 已迁 `tools/export/`；仅 `real_b0` 硬件 adapter 未实现 |
| 传感器 profile 配置化 | 布局参数 + 读取/录制校验 + adapter 绑定 + runner 能力位完成 | `configs/sensors/{echo_omniscan3d,legacy}.yaml` + `sonar_layout_config`；`read_layout`/`fls_profile`/`sonar_mount`/adapter profile/runner 能力判断均按 YAML；坐标系统一 FLU；新增传感器类型仍需 adapter，原生二进制路径仍在 runner |
| 扫描数据路径 image→SonarScan | 短程 3 对 + 宽域 1 对通过，宽域多轮待测 | 云节点 `--scan-topics`、`scan_matches_spec` 校验、`scan_body_points`；黄金等价测试（Echo/Omni）；runner `--sonar-scan-topics` 接线 + publish_ms 指标；短程 3 对 6/6 + 宽域 1 对 2/2 completed、0 loss、0 拒绝、真值无退化（见 `docs/experiments/20261225_scan_topics_ab.md`）；默认仍 image |
| bringup 配置化 | 部分完成 | `configs/bringup/{sim_b0,real_b0}.yaml` + `b0.bringup.runtime_config`；runner `--bringup`（默认 `sim_b0`），默认声纳 profile 与 3 个原生估计器二进制路径由 YAML 提供；`real_b0` 为 `planned` 占位，硬件 adapter 未实现 |
| 4 冻结核心 | 完成（基线） | 核心层 import 检查 + image/scan 黄金等价 + `contracts.CONTRACTS_VERSION="1.0"` + `tests/b0/test_core_regression.py` 跨层冒烟；破坏性接口改动须 bump 版本并跑 `tests/b0` |
| 5 清理归档 | 完成 | 测试/审计/探针已搬（含 stage4 10 个 `audit_*`）；旧路径已更新；`tools/export/` 已建；`tools/score/`（13）与 `tools/plot/`（4）已迁入并同步导入方/测试/文档；docs 四分类完成（overview/runbooks/experiments/decisions/templates/legacy + ADR 0001/0002） |

## 剩余事项（固定清单，2026-12-25 冻结）

迁移计划 0–5 阶段本身均已完成；`stage3` 旧入口按设计保留薄包装，不再改动。之后只剩 2 项，不再增加：

1. **`real_b0` 真实硬件 bringup**（`configs/bringup/real_b0.yaml` 保持 `status: planned`）：缺真实声纳/相机/IMU/推进器驱动与硬件，当前环境无法实现。
2. **可选验证**：宽域 image↔SonarScan A/B 再加重复对（目前短程 3 对 + 宽域 1 对）；不改变默认路径。

## 阶段 0：基线与清单（不改变运行行为）

- 保留当前可运行 commit 作为基线；
- 列出运行入口、依赖、测试命令和现有录包；
- 把本次架构迁移写成文档；
- 不做目录搬迁、不改默认参数、不改安全合同。

## 阶段 1：骨架与契约（不改现有入口）

- 建立 `src/b0/` 骨架和分层 README；
- `contracts` 先定义：
  - `SensorProfile`：FOV、量程、频率、安装几何、噪声、时间语义；
  - `SonarScan` / `StereoFrame` / `ImuSample` / `PressureSample`；
  - `PoseEstimate` / `MapUpdate` / `PlanRequest` / `ControlCommand`；
  - `SonarFactorPlugin` / `MapBackend` / `Planner` / `Controller` 接口；
- 写 contract 单元测试；旧 `stage1~4` 完全不动。

## 阶段 2：垂直切片

先打通一条完整链路，不按文件夹盲搬：

```text
Stonefish Echo 仿真
  -> adapters/sim_stonefish/echo_adapter
  -> contracts.SonarScan
  -> localization/factors 的声纳因子接口
  -> 与旧估计路径做 golden replay 对比
```

验收：同一份录包旧/新路径输出可解释一致或符合验收误差；现有测试通过；旧入口仍能运行。

## 阶段 3：按领域迁移

按以下顺序逐块迁，每块都保留旧入口兼容层：

1. `adapters`：Echo、Omni、相机、IMU、压力、推进器、录包；
2. `localization`：SVIn2/OKVIS 估计器、反馈合同、协方差、声纳因子插件；
3. `mapping`：点云、FLS/Omni 融合、RTAB/OctoMap、planning volume；
4. `navigation`：Nav2 replanner、路线、安全走廊、动态 slab；
5. `control`：pilot、hold、approach guard、推进器分配；
6. `bringup`：`sim_b0.yaml`、`real_b0.yaml`、启动组合。

每迁一块验证：旧测试 + 新接口测试 + 至少一个回放或短冒烟。

## 阶段 4：冻结核心

- `contracts` 版本化；
- 核心层建立 golden replay / 回归测试；
- 新传感器只改 `adapters/` + `sensor_profiles`；
- 新声纳因子只加插件；
- 仿真/实机切换只改 `bringup`；
- 核心接口变更必须记录设计决策并跑完整回归。

## 阶段 5：清理与归档

- 测试统一到 `tests/`；
- `audit_*`、`build_*probe`、`score_*`、`plot_*`、`export_*` 移到 `experiments/`；
- 旧 handoff 和废弃脚本移入 `legacy/` 或 `tools/handoff/`；
- `docs/` 分为 `overview/runbooks/experiments/decisions/legacy`；
- 旧 `stage1~4` 只保留已确认无调用者的兼容包装，最后再移除。

## 迁移原则

- 不改变当前已验收的安全合同和默认算法参数；
- 不删 `evidence/local-b0`（旧 handoff 脚本仍引用）；
- 先做薄包装和兼容层，确认无调用后再删旧实现；
- 迁移期间新功能（尤其漂移修复）直接写在新 `localization/` 结构中，不再向 `stage3` 根目录堆脚本。
