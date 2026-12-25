# 20261224 仓库目录整理方案（underwater-inspection-ros2）

状态：方案（未执行移动）
背景：用户 2026-12-21 指出 stage1–4 里算法、运行脚本、测试、诊断/审计、AI 一次性探针混在同一层，GitHub 上难读；
要求重新规划目录：生产算法/ROS2 runtime 进包内，测试进统一 `tests/`，一次性 `audit_/build_/score_/plot_`
放 `experiments/` 或 `tools/`，证据/输出在 `evidence/` 或 `reports/` 且不提交大文件，`docs/` 分
runbook/design/experiments/archive；换传感器只改对应模块，其余冻结；命名规则统一。

## 现状（2026-12-24 盘点）

| 目录 | 顶层文件 | 说明 |
|---|---:|---|
| `stage1/` | 4 | Stonefish 仿真/场景/桥（保持） |
| `stage2/` | 22 | SVIn2/OKVIS 构建与反馈契约（保持） |
| `stage3/` | 238 py | 主链路 runner、live_* 路由/声纳、以及大量 audit_*/run_*/t2_*/score_*/build_*/pillar_*/replay_*/pipe_*/plot_*/export_*/sonar_* 混在一起；`stage3/tests/` 151 个测试 |
| `stage4/` | 51 py | 离线评测/导出/规划体工具（`volume_planner.py` 等） |
| `src/` | — | b0 adapters（保持） |
| `scripts/` | 7 | handoff 脚本（manual*.sh / rviz.sh / restore175.sh 等） |
| `tests/b0/` | 10 py | 已部分整理的 adapter 测试 |
| `experiments/replays/` | 6 py | 已部分整理的回放/评分探针 |
| `tools/build/` | 1 sh | 构建脚本 |
| `docs/` | 13 | `experiments/`、`architecture/`、`templates/` + 若干散装 md |
| `evidence/` | — | 运行证据（不提交大文件；raw 走 E 盘/丢弃模式） |

现状痛点：
- `stage3/` 顶层 238 个 py 文件（audit 37、run 26、live 21、t2 15、score 13、build 13、pillar 6、replay 4、pipe 4、plot 4、export 4、sonar 4、其他 ~80）。
- `stage3/tests/` 151 个测试与生产代码混在 `stage3` 里；其中有 135 个用 `parents[1]`、12 个用 `parents[2]` 做
  `sys.path.insert`，直接移动会断导入。

## 原则

1. **生产调用链同目录可 import，不动**：`stage3/` 里的主链路模块（`run_b0_live_opti_acoustic.py`、
   `live_opti_acoustic_*.py`、`live_nav2_replanner.py`、`slab_filter.py`、`sonar_hardware.py`、`volume_planner`
   等在 `stage4`）以及 runner 通过 `HERE/'xxx.py'` 相对路径拷贝/启动的模块——**保持在 `stage3/`（或 stage4）**；
   它们互相 `import` 是平级导入，不挪。
2. **测试统一到顶层 `tests/`**：加 `tests/conftest.py` 把 `stage3/`、`stage4/`、`stage2/`、`stage1/` 加进
   `sys.path`（并保留 `tests/b0/` 现有 conftest 逻辑）；`stage3/tests/*` 搬到 `tests/stage3/`（`test_*`），
   批量改 `parents[1]`/`parents[2]` 路径插入；stage4 的测试（若有）同理到 `tests/stage4/`。
3. **一次性/离线代码进 `experiments/`**：`stage3/audit_*`、`stage4/audit_*` → `experiments/audits/`；
   `build_*_probe*`、`*_probe.py`、`replay_*`、`t2_*` 等一次性诊断 → `experiments/probes/`；
   已有的 `experiments/replays/` 保留。
4. **可复用工具进 `tools/`**：`export_*`、`fuse_*`、`score_*`（离线评分）、`plot_*` 等会反复用的 → `tools/`
   （或沿用 `stage4/` 的离线工具目录），并保证被测试/文档引用路径同步更新。
5. **文档归 `docs/`**：按 `docs/overview/documentation-standards.md`（`overview/`、`runbooks/`、`experiments/`、`decisions/`、`templates/`、`legacy/`）；
   本文件早先写的 `runbook/design/experiments/archive` 分类作废（2026-12-25 更正）；2026-12-25 已按该标准完成分类，根目录 README/HANDOFF 保留。
6. **证据/输出不进 git**：`evidence/` 保持 untracked；大文件走 `/mnt/e/B0-raw` 或 `B0_RAW_MODE=discard`。
7. 每次移动是一个独立提交，移动后跑全量测试（`pytest -q tests stage3/tests` 或新 `tests/`）确认 900+ passed；
   同步改 `.local/run_echo_short_opts.sh`、`scripts/handoff/*.sh`、文档与 `docs/experiments/*` 里的路径。
8. 命名规则：`test_*.py`（测试）；`audit_*.py`（只读审计）；`run_*.py`（运行入口）；`live_*.py`（在线节点/路由）；
   `*_probe.py` / `build_*_probe.py`（一次性诊断）；`export_*.py`/`fuse_*.py`（工具）；`plot_*.py`（可视化）。

## 目标布局（建议）

```
src/b0/                      # ROS2 adapters（不动）
stage1/ stage2/ stage3/ stage4/   # 生产算法/运行时 + 直接依赖（只留主链路模块与其依赖）
tests/
  conftest.py                # sys.path 注入 stage1/2/3/4
  b0/                        # 现有 adapter 测试
  stage3/                    # 原 stage3/tests/*
  stage4/
experiments/
  replays/                   # 现有
  audits/                    # audit_*（只读审计）
  probes/                    # 一次性探针（build_*_probe、*_probe、replay_*、t2_*）
tools/
  build/                     # 现有
  export/ fuse/ score/ plot/ # 可复用离线工具
docs/
  runbook/ design/ experiments/ archive/
evidence/                    # 不提交大文件
```

## 分阶段执行步骤（每步一提交，跑测试）

1. **测试迁移（收益最大、最机械）**
   - `git mv stage3/tests tests/stage3`；新增 `tests/conftest.py`（注入 `stage3`、`stage4`、`stage2`、`stage1` 路径；
     继承 `tests/b0/conftest.py` 的设备/fixture 设置）。
   - 批量改写 `tests/stage3/*.py` 中 `Path(__file__).resolve().parents[1]` → `.../stage3`（原 stage3/tests 的 parents[1]=stage3）
     以及 `parents[2]` → `parents[1]`（原 repo root）；逐文件抽检。
   - 运行 `pytest -q tests stage3/tests` 期望全绿；改 `.local` 与文档里的测试路径。
2. **审计/探针迁移**
   - `git mv stage3/audit_*.py stage4/audit_*.py experiments/audits/`；`build_*_probe*`、`*_probe.py`、`replay_*`、
     `t2_*` → `experiments/probes/`；同步改 `tests/stage3/test_audit_*.py` 等导入路径（`sys.path.insert` 加
     `experiments/audits`、`experiments/probes`）。
   - 运行测试与 `python3 -c "import ..."` 抽检。
3. **工具整理**
   - `export_*`、`fuse_*`、`score_*`、`plot_*` → `tools/` 对应子目录（或保留 `stage4/` 并在 README 说明）；
     改文档/测试引用。生产 runner 若 `HERE/'fuse_*'` 之类引用则保留原处不动。
4. **文档分类**（2026-12-25 已执行）
   - `docs/experiments/*` 保持（并入调研/日期记录）；原 `docs/architecture/*` → `docs/overview/`；
     `docs/handoff-175.md` → `docs/runbooks/`；旧 demo/历史文档 → `docs/legacy/`；新增 `docs/decisions/`（ADR 0001/0002）。
5. **收尾**
   - 根目录 README 增加目录说明与常用命令；提交后推送；更新 memory 与 PROJECT_LOG。

## 风险与边界

- 不移动：主链路 runner 依赖的同目录模块（`live_opti_acoustic_*.py`、`live_nav2_replanner.py`、
  `slab_filter.py`、`sonar_hardware.py`、`run_b0_live_opti_acoustic.py`、`fls_profile.py`、`sonar_hardware.py`、
  `manual_sim.py`、`manual_web.py`、`manual_live_bridge.py`、`live_opti_acoustic_manual.py`、`volume_planner.py` 等）。
- `stage3/tests` 里测试文件内部路径 `ROOT = Path(__file__).resolve().parents[2]`（12 个）需要改 `parents[1]`。
- `scripts/handoff/*.sh`、`.local/*.sh` 中的硬编码路径（`stage3/run_b0_multiview_survey.py` 等）在移动前逐个 grep 核对。
- 建议在独立分支 `feat/b0-repo-layout` 上做，每个阶段一个提交；合并前全量测试。

## 执行进展（2026-12-25）

- [x] 阶段 1 测试迁移：`stage3/tests` → `tests/stage3`（151 文件），sys.path 改写（`bc0f6ed` + `f363d6a`）。
- [x] 阶段 2 审计/探针迁移（主要部分，`ec92f9e`）：36 个 `stage3/audit_*.py` → `experiments/audits/`
  （`audit_b0_live_rtabmap.py` 留 stage3，被 `run_t2_mapping_bringup` 引用）；16 个 `build_*`/`probe_*`/`t2_held_probe`
  → `experiments/probes/`；新增 `tests/stage3/conftest.py` 注入 stage1–4 与 experiments 目录；
  `plot_t2_velocity_mode`/`score_t2_sector_capture` 加路径引导；`pytest -q tests/stage3 tests/b0` = 949 passed（2 既有环境失败）。
- [ ] 阶段 3 工具整理：`export_*`/`fuse_*`/`score_*`/`plot_*` 多数被生产 runner 直接 import（如 `export_b0_octomap_3d`、
  `fuse_fls_free_space`）或互相引用，留待专门分支。
- [ ] 阶段 4 docs 分类：已加 `docs/README.md` 索引；按 `documentation-standards.md` 建 `overview/runbooks/decisions/legacy/`
  并归位散装 md，待后续。
- [ ] 阶段 5 收尾 README 目录说明。

### 规则补充与遗留（2026-12-25）

- 文档分类以 `documentation-standards.md` 为准，本文件旧写法（`runbook/design/experiments/archive`）作废。
- 未按原则 7 同步的旧路径：11 个被跟踪文件、19 处（`stage3/README.md` 6 条 audit 命令，`docs/experiments/` 5 个文档，
  `docs/experiments/paper-inspired-tests-20261221.md`、`stage4/720p_gpu_handoff.md`、`evidence/.../README.md`）；修复前照抄命令会报文件不存在（2026-12-25 已全部更新）。
- `bc0f6ed`（纯改名）单独检出时测试是坏的，sys.path 改写晚一提交在 `f363d6a`；此后重构须一个提交内完成“搬迁+引用修复+测试”再提交。
- ~~`stage4/audit_*.py` 10 个未搬 `experiments/audits/`~~ → 2026-12-25 已搬并补齐 `stage4/tests/conftest.py` 路径；11 个文件 19 处旧路径已更新；`tools/export/` 已建（4 个导出工具迁入）；`tools/score/`（13）与 `tools/plot/`（4）已建；docs 四分类已执行（architecture→overview、handoff→runbooks、旧文档→legacy、新增 decisions/ADR）；`tools/` 其余仍只有 `build/`；未建 `feat/b0-repo-layout` 分支（提交在
  `feat/b0-echo-omniscan3d-sonar`）；无 repo-layout 主题备份（`.local/backups/` 仅有 12-22 的 `new-layout-*` 实验备份）。
- 分层代码框架进度与“换传感器只换配置”验收定义见 `migration-plan.md`。
