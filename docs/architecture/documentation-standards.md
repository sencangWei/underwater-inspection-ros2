# 工程文档与 Markdown 规范 v1

本文件规定本仓库的 README、架构文档、模块文档、ADRs、运行手册和实验报告怎么写、放哪里。命名规则见 `naming-conventions.md`，分层迁移见 `migration-plan.md`。

## 0. 适用范围与迁移状态（2026-12-25 补充）

本文件是 `docs/` 目录分类和 Markdown 写法的唯一规则；`20261224_repo_layout_plan.md` 早先写的 `runbook/design/experiments/archive` 分类作废，按本文件的 `overview/runbooks/experiments/decisions/templates/legacy` 执行。

当前过渡状态：已存在 `docs/experiments/`、`docs/templates/`、`docs/architecture/`（含设计文档与迁移计划）；`docs/overview/`、`docs/runbooks/`、`docs/decisions/`、`docs/legacy/` 待建；根目录散装 md（`b0-mapping-run-*.md`、`复盘.md`、`验证结果.md` 等）后续按类型归位，`README.md`、`HANDOFF.md` 留仓库根。

## 参考的开源规范

- **Diátaxis**：https://diataxis.fr/ —— 文档按读者目的分成 Tutorial / How-to / Reference / Explanation 四类。
- **The Good Docs Project Templates**：https://github.com/thegooddocsproject/templates —— 提供 concept / task / reference 模板与写作风格指南。
- **Standard Readme**：https://github.com/RichardLitt/standard-readme —— README 的章节顺序与最小要求。
- **MADR（Markdown ADR）**：https://github.com/adr/madr —— 架构决策记录模板。
- **arc42**：https://arc42.org/ —— 实用的软件架构文档模板；配合 C4 模型描述系统边界与模块关系。
- **Write the Docs — Docs as Code**：https://www.writethedocs.org/guide/docs-as-code/ —— 文档随代码评审、版本控制和 CI 检查。
- **Google Developer Documentation Style Guide**：https://developers.google.com/style —— 清晰、面向读者、术语一致的写作风格。
- **Keep a Changelog / Semantic Versioning**：版本与变更记录规范。

## 1. 文档类型与目录

`docs/` 按读者目的分类，不按“谁写的”分类：

```text
docs/
├── overview/          # Explanation：架构、数据流、设计概念
├── runbooks/          # How-to / task：怎么启动、恢复、验收、排查
├── experiments/       # 实验报告、A/B、论文调研、失败记录
├── decisions/         # ADR：关键方案/接口/参数取舍
├── templates/         # README、ADR、runbook、实验报告模板
└── legacy/            # 历史文档、旧 demo、旧交接（明确标注非当前主线）
```

写文档前先确定读者和类型：

- **Tutorial**：带新手一步步跑通一个例子；本仓库入门流程放 `docs/runbooks/getting_started.md`。
- **How-to / Runbook**：目标明确的操作步骤，例如恢复 B0、跑一次宽域验证。
- **Reference**：接口、参数、topic/frame、配置字段、错误码；可由 docstring 生成。
- **Explanation**：为什么这样设计、数据流、架构约束、tradeoff。

## 2. 根 README.md

根 README 只做入口，不写长篇历史；按 Standard Readme 的思想组织：

1. 标题和一句话定位（当前主线是 B0 声纳 SLAM/建图/导航，不是早期 demo）；
2. 当前状态 / 支持范围与不支持范围；
3. 快速开始（最短可运行命令、依赖、环境要求）；
4. 目录地图（`src/b0/`、`adapters/`、`core`、`tests/`、`experiments/`、`tools/`、`docs/`）；
5. 目前主要入口/链接到 runbook；
6. 测试与验证命令；
7. 贡献/安全/许可；
8. 详细内容链接到 `docs/`，不要塞满 README。

要求：

- 命令必须可复制执行；变量用占位符并注明；
- 不把历史实验流水账放 README，实验放 `docs/experiments/`；
- 不提交大录包、运行日志、模型文件或密钥；
- 中文为主可以，但标识符、命令、文件名保持英文/小写 snake_case；
- 链接使用仓库相对路径，CI 检查断链。

## 3. 每个模块/包的 README

每个 `src/b0/<layer>/README.md` 或 ROS 2 包 README 使用统一模板（见 `docs/templates/module_README.md`），至少包含：

- 目的与负责范围；
- 不负责什么（non-goals）；
- 允许依赖与禁止依赖（例如只依赖 `contracts`，禁止依赖 `adapters/sim_stonefish`）；
- 输入/输出契约与 topic/frame；
- 对外公开 API 或入口；
- 配置和 sensor profile；
- 验证方式（单元测试、回放、golden case）；
- 当前状态（active / experimental / legacy）和迁移备注。

算法模块 README 不放 `audit_*`、`probe_*`、测试说明堆砌；测试细节放到 `tests/<layer>/README.md`。

## 4. 架构文档

架构文档按 arc42 的实用子集组织（不需要每次写满 12 章）：

1. 背景与目标；
2. 约束（安全合同、实时性、坐标系、硬件）；
3. 上下文与边界（谁是外部系统/适配器）；
4. 分层与模块（`contracts` / core / adapters / bringup）；
5. 运行视图/数据流（传感器 → 观测 → 定位 → 建图/规划 → 控制）；
6. 关键接口与错误处理；
7. 质量/验证策略；
8. 决策记录索引（链接 `docs/decisions/`）。

图优先用 Mermaid 或文字描述，能看出依赖方向和数据流即可；需要画系统上下文/容器/组件时参考 C4 模型。

## 5. 架构决策记录 ADR

每个会影响接口、依赖方向、安全合同或长期维护成本的决策写一个 ADR，放 `docs/decisions/NNNN-title.md`，使用 `docs/templates/adr.md`（基于 MADR）：

- Status（proposed / accepted / rejected / deprecated）
- Date
- Context and Problem Statement
- Decision Drivers
- Considered Options
- Decision Outcome
- Consequences（好/坏/代价）
- Confirmation（怎么用测试/评审确认）
- More Information

ADR 里写“为什么”和“放弃了什么”，不要写成实现教程。

## 6. Runbook 运行手册

放 `docs/runbooks/`，使用 `docs/templates/runbook.md`：

- 适用场景与前置条件；
- 环境/镜像/目录要求；
- 命令（复制即可执行）；
- 预期输出与通过标准；
- 失败排查（最常见 3–5 个原因）；
- 数据保存位置与清理方式；
- 安全注意事项（真值隔离、250 ms 时效、净空、限速等）。

## 7. 实验报告

放 `docs/experiments/`，文件名 `YYYYMMDD_topic.md`，使用 `docs/templates/experiment_report.md`：

- 问题/假设；
- 配置和对比组（只改一个变量）；
- 指标、数据窗口、样本量；
- 结果表/命令/证据路径；
- 结论与是否进入默认配置；
- 局限和失败记录；
- 复现命令。

## 8. Markdown 写作与检查

- 标题层级从 `#` 开始，一个文档只用一个一级标题；标题短而具体。
- 代码块标注语言（`bash`、`python`、`yaml`、`text`）；命令和路径可直接复制。
- 表格用于对比/字段说明，不把长篇解释塞表格。
- 使用相对链接链接仓库文件；外部参考给出来源标题和 URL。
- 术语统一：本文档和 `naming-conventions.md` 中的术语优先；不要在文档里混用 `SLAM/定位/里程计` 指同一个东西。
- 面向读者写：先说结论/用途，再写步骤；少用“显然、简单地、只需”等假设性表述。
- 每次改动文档随代码同一 PR/commit 评审；推荐 CI 加 markdownlint、断链检查和 Vale/人工 review。
- 不提交过期路径、临时实验草稿、个人机器绝对路径；把个人路径放命令占位符或环境变量。
- 数据与证据只写摘要、路径、指标和结论，不把巨量日志贴进 Markdown。

## 9. 文档状态标记

文档或模块 README 头部可加一行状态：

```text
状态：active | experimental | deprecated | legacy
最后验证：YYYY-MM-DD
```

`legacy/` 下的文档必须明确说明不适用于当前 B0 主线。
