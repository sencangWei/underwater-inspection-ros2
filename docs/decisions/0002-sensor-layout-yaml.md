# 0002 传感器布局 YAML 配置化与能力位

- Status: accepted
- Date: 2026-12-25
- Context: 原 `stage3/sonar_hardware.py` 和 `echo_adapter.py` / `omni_adapter.py` 把安装位姿、FOV、量程、频率写死在 Python 常量里；换声纳或改安装位置要改核心解码/场景代码，违背“核心冻结、换传感器只改配置/适配器”的分层目标；`runner` 还按 `--sonar-profile == 'echo_omniscan3d'` 名字分支。
- Decision:
  - `configs/sensors/<profile>.yaml` 作为传感器布局唯一数据源：每个 sensor 含 `name`/`sensor_id`/`topic`/`scan_topic`/几何/FOV/量程/频率/安装 FRD 位姿/噪声/`hardware_*`；profile 级有 `allow_any_rate`、`capabilities`。
  - `b0.adapters.sim_stonefish.sonar_layout_config` 校验加载 YAML；adapter 的 `SensorProfile` 由 YAML 构造并统一为 body FLU（与 stage3 odometry 同基准）。
  - 云节点可 `--scan-topics` 只消费各传感器 `SonarScan`；`scan_matches_spec()` 对 sensor_id/frame_id/几何/mount 做 fail-closed 校验。
  - runner 用 YAML 能力位（`svini2_sonar_factors`、`native_fls_orbit`）和 layout 内容（是否含 Omni）判断，不再比较 profile 名字；`--bringup` 选择 `configs/bringup/*.yaml` 提供默认 profile 与原生估计器路径。
  - 旧路径（`stage3/sonar_hardware.py`、`stage4/*`、`stage3/slab_filter.py` 等）保留薄 shim。
- Consequences: 改安装/FOV/量程/频率只改 YAML；新增同类型传感器 profile 不改代码；核心层 `contracts/localization/mapping/navigation/control` 保持不 import adapters/stage*/ROS（有自动检查）。代价：YAML schema 与 profile 构造逻辑需要维护；`real_b0` 硬件 adapter 尚未实现。
- Confirmation: `tests/b0/test_sonar_layout_config.py`、`test_sonar_scan_equivalence.py`、`test_bringup_config.py`、`test_planning_core.py`、`test_control_core.py`、`test_mapping_fusion.py`；短程 3 对 + 宽域 1 对 image↔SonarScan A/B（`docs/experiments/20261225_scan_topics_ab.md`）。
