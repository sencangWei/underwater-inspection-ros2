# 0001 docs 目录分类规则归一

- Status: accepted
- Date: 2026-12-25
- Context: `20261221` 的 `documentation-standards.md` 规定 `docs/` 按 Diátaxis 分为 `overview/`、`runbooks/`、`experiments/`、`decisions/`、`templates/`、`legacy/`；`20261224` 的 repo layout plan 又写了 `runbook/design/experiments/archive` 四类，而实际目录是 `architecture/experiments/templates` 加散装 md，三套不一致，文档引用与迁移无所适从。
- Decision: 以 `documentation-standards.md` 的分类为唯一规则。`docs/architecture/*` 并入 `docs/overview/`（过渡目录取消）；`docs/handoff-175.md` 进 `docs/runbooks/`；旧 demo/历史文档进 `docs/legacy/`；调研/日期型记录进 `docs/experiments/`；决策记录进 `docs/decisions/`。
- Consequences: 正面——一套分类、每类读者明确；根 README 与索引可长期稳定。代价——历史文档路径变化，需要同步更新仓库内链接（已更新根 README、evidence 索引与 `src/b0/README.md`）。
- Confirmation: `docs/README.md` 索引与实际目录一致；`git grep "docs/architecture"` 无残留；Markdown 相对链接检查通过。
- More Information: `docs/overview/documentation-standards.md`、`docs/overview/20261224_repo_layout_plan.md`。
