# 2026-12-10 参数变更记录

| 参数 | 位置 | A | B | 依据与用途 |
|---|---|---:|---:|---|
| 水平速度求解搜索上限 | `tools/score/score_t2_sector_capture.py`，现有 `--fixture-speed-envelope` | 0.35 m/s（冻结生产 policy 的默认口径） | 0.48 m/s（仅显式离线夹具评分） | [原先同路径夹具的成对预检](../T2_programmed_sector_ab_04/README.md) 已验证末段实际水平速度高于 0.35 m/s。0.48 来自既有 0.30 m/s 来流和 0.18 m/s 指令设计速度之和，向量可能非正交。 |
| 新版 720p 夹具评分命令 | `stage3/README.md` | 示例命令未显式包含夹具速度范围 | 示例显式 A/B，单列 `--fixture-speed-envelope`，证明同包效果后用于复核末段 | 避免仅凭旧的离线评分结果把晚段非收敛判断为回波不足。 |

不修改冻结的 `policy.json`、实时声学路由、仿真场景、传感器配置、SVIn2 或控制门限。
