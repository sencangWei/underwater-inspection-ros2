# b0 core package skeleton

新架构骨架，当前只定义目录和依赖方向，不承载运行入口。旧 `stage1~4` 在迁移完成前保持可用。

分层：`contracts` -> 算法核心（`localization` / `mapping` / `navigation` / `control`）；`adapters` 依赖 `contracts`；`bringup` 负责组合。禁止核心反向依赖仿真器、传感器驱动或实验脚本。

规范见 `docs/architecture/naming-conventions.md`，迁移计划见 `docs/architecture/migration-plan.md`。
