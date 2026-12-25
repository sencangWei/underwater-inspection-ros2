# docs 索引

文档分类与写法以 `architecture/documentation-standards.md` 为准（目标目录：`overview/`、`runbooks/`、`experiments/`、`decisions/`、`templates/`、`legacy/`；20261224 起逐步整理，尚未建齐）。

## 架构与规则

- `architecture/migration-plan.md`：分层架构目标、换传感器只换配置的验收定义、补充操作规则、当前进度。
- `architecture/naming-conventions.md`：命名规范 v1（包/文件/符号/topic/frame/配置/文档）。
- `architecture/documentation-standards.md`：文档分类（Diátaxis）与 Markdown 规范；`docs/` 分类的唯一规则。
- `architecture/dependency-inventory.md`：2026-12-21 迁移基线清单（历史快照）。
- `architecture/echo_vertical_slice.md`：Echo 垂直切片（contracts + adapter + 因子）验证记录。
- `architecture/20261224_repo_layout_plan.md`：仓库目录整理方案与执行进展（含遗留问题）。

## 当前目录（过渡期）

- `architecture/`：架构/设计/规范文档（过渡目录，后续归 `overview/` 与 `decisions/`）。
- `experiments/`：实验记录，按日期：
  - `20261222_new_layout_planning_dynamic_nav.md`：新声纳布局 planning volume 与动态 Nav2
  - `20261222_blind_goal_one_command.md`：清水盲设一键导航（含第 3 项补口：逐段 3D 认证、走廊扫测、实测规划体）
  - `20261224_clear_water_acceptance.md`：清水方向验收报告
  - `20261224_manual_live_chain.md`：手动控制/手动建图接入主链路 + 手动→自动
  - `20261224_moving_obstacle_blind.md`：移动障碍穿越盲设走廊
  - `20261225_full3d_planner_and_repeats.md`：多轮重复验证 + 全 3D 规划器（joint 3-D A*）
  - `20261225_scan_topics_ab.md`：全传感器 SonarScan 话题路径短程 A/B（3 对，原速 1×）
  - 其余为更早的声纳/估计器/回环等记录
- `templates/`：README / ADR / runbook / 实验报告模板。
- 待建：`overview/`、`runbooks/`、`decisions/`、`legacy/`。
- 仓库根其他说明：`README.md`、`HANDOFF.md`、`docs/复盘.md`、`docs/上游选择.md`、`docs/验证结果.md` 等（后续按类型归位）。
