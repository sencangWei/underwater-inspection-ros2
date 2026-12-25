# bringup

应用组合层：选择 `sim_b0` / `real_b0` 与传感器 profile，组合 adapters 与核心模块；不写算法和传感器解码细节。

- `configs/bringup/{sim_b0,real_b0}.yaml`：运行模式（`mode`/`source`/`status`）、默认传感器 profile、原生估计器二进制路径；
- `runtime_config.py`：`load_bringup(name|path)` → `BringupConfig`；`estimator(key, required=)` 解析并校验二进制；`require_runnable()` 拒绝尚未实现的非仿真 bringup；
- runner 通过 `--bringup` 选择 profile（默认 `sim_b0`），`--sonar-profile` 默认值来自 bringup 的 `default_sonar_profile`。
