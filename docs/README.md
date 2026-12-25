# docs 索引

分类规则见 `overview/documentation-standards.md`（Diátaxis）：`overview/`、`runbooks/`、`experiments/`、`decisions/`、`templates/`、`legacy/`。

## overview（架构/设计/规范）

- `overview/migration-plan.md`：分层架构目标、换传感器只换配置的验收定义、补充操作规则、当前进度。
- `overview/naming-conventions.md`：命名规范 v1（包/文件/符号/topic/frame/配置/文档）。
- `overview/documentation-standards.md`：文档分类与 Markdown 规范（`docs/` 分类唯一规则）。
- `overview/dependency-inventory.md`：2026-12-21 迁移基线清单（历史快照）。
- `overview/echo_vertical_slice.md`：Echo 垂直切片（contracts + adapter + 因子）验证记录。
- `overview/20261224_repo_layout_plan.md`：仓库目录整理方案与执行进展（含遗留问题）。

## runbooks（操作步骤）

- `runbooks/handoff-175.md`：第 175 轮安装、容器启动和验收。
- 仓库根 `HANDOFF.md`（新机交接总入口）与各实验文档的“复现/用法”小节。

## experiments（按日期实验记录）

- `experiments/20261222_new_layout_planning_dynamic_nav.md`：新声纳布局 planning volume 与动态 Nav2
- `experiments/20261222_blind_goal_one_command.md`：清水盲设一键导航（含第 3 项补口：逐段 3D 认证、走廊扫测、实测规划体）
- `experiments/20261224_clear_water_acceptance.md`：清水方向验收报告
- `experiments/20261224_manual_live_chain.md`：手动控制/手动建图接入主链路 + 手动→自动
- `experiments/20261224_moving_obstacle_blind.md`：移动障碍穿越盲设走廊
- `experiments/20261225_full3d_planner_and_repeats.md`：多轮重复验证 + 全 3D 规划器（joint 3-D A*）
- `experiments/20261225_scan_topics_ab.md`：全传感器 SonarScan 话题路径短程 + 宽域 A/B
- `experiments/b0-mapping-run-20261217.md`：B0 建图/定位阶段记录
- `experiments/paper-inspired-tests-20261221.md`、`experiments/sonar-slam-open-source-survey-20261221.md`：论文调研与测试
- 其余为更早的声纳/估计器/回环等记录。

## decisions（ADR）

- `decisions/0001-docs-taxonomy.md`：docs 目录分类规则归一（documentation-standards.md 为准，architecture/ 并入 overview/）。
- `decisions/0002-sensor-layout-yaml.md`：传感器布局 YAML 配置化、能力位与 SonarScan 消费边界。

## templates

- `templates/{module_README,adr,runbook,experiment_report}.md`。

## legacy（早期 demo/历史文档，非当前主线）

- `legacy/复盘.md`、`legacy/验证结果.md`、`legacy/上游选择.md`、`legacy/远端恢复验证.md`、`legacy/mapping-plan-20261217.md`、`legacy/b0-startup-perf-20261217.md`。

仓库根：`README.md`（早期 demo 入口 + 当前交接链接）、`HANDOFF.md`（新机交接）。
