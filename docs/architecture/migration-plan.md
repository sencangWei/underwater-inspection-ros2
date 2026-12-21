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

## 当前状态

- 早期 demo：`src/underwater_inspection/`，保持不动并视作 legacy baseline。
- 当前 B0 运行代码主要在 `stage1~stage4`，文件数量多且职责混杂：
  - `stage3` 约 434 个文件，其中 Python 约 245 个；
  - 混有运行入口、`audit_*`、`build_*probe`、`score_*`、`compare_*`、`plot_*`、`export_*`、replay 和测试；
  - `stage2`、`stage4` 也有同类混合。
- 这些文件在迁移期间先保留，通过薄包装继续运行。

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
