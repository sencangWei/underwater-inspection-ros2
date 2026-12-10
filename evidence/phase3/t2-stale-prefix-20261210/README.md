# T2 浑水声呐断档 · 过期后启用已采集声束

原录包 #01 的最长声呐更新间隔从 **7.70 秒降到 4.80 秒**。#04 从 **5.00 秒降到 4.90 秒**。两份 720p 仿真原包逐条重放，真值只在结果生成后评分。这个修复没有接飞控或测量 ROS 实时延迟，不视为连续定位已验收。

## 原因与依据

#01 在 +17.69 秒接纳一次更新后，+19.09 秒的完整扫描重复占用了已接纳的声束，+20.49 秒因双向秩比 0.213／0.196 不足被拒，+21.79 秒的完整同扇区匹配没有收敛。维持这些拒绝规则。改用 +21.69 秒已收到的 **60 个连续原始角度**（−63 至 −4），双向秩比 **0.245／0.323**，留出点各 4／5 个，留出平面 RMS **13.24 mm**。独立真值在事后对账的相对位移误差 **4.87 mm**。这说明原整扫候选失败并不代表这个时段所有已采集回波都不可用。

Centrale Nantes 的开源 Ping360 驱动分别提供带测量角和回波的原始 `echo` 与面向显示的扫描消息。ICRA 的机械声呐方案也在单条声束上建模，不过原方案使用 DVL，本修复不移植它的定位后端。借用的做法是直接以当时已收到的逐束观测形成匹配候选，不补造没扫描的角度。 [Ping360 驱动与消息定义](https://github.com/CentraleNantesRobotics/ping360_sonar/tree/ros2) · [ICRA 机械声呐逐束建模](https://doi.org/10.1109/ICRA57147.2024.10609976)

`--stale-recovery` 仅在已有声呐的原测量源龄超过当前 **3.5 秒**时尝试。用同一机械扇区内两段相向、连续、未被消耗的实际声束，仍经原有 IMU／压力因果时间约束、双向秩、留出点和完整配准门槛。与恢复决策同刻可用的普通结果优先。后续与恢复结果重叠的整扫不会重复计入。默认行为不变，不使用真值速度、坐标或已知地图作为输入。

| 原包 | 最大更新间隔 | 独立声呐更新数 | 连续水平轨迹 RMS | 终点水平误差 |
| --- | ---: | ---: | ---: | ---: |
| #01 | 7.70 → 4.80 s | 11 → 12 | 0.320 → 0.293 m | 0.562 → 0.469 m |
| #04 | 5.00 → 4.90 s | 11 → 11 | 0.292 → 0.279 m | 0.386 → 0.345 m |

#01 中段最长无新鲜声呐支持 **4.88 → 1.98 秒**。#04 为 **2.05 秒**不变。每份跑一次基线与一次候选，先生成输出再决定是否打开真值评分，两种方式输出的 `xy.csv` 逐字节相同。各次恢复的方向秩、留出误差、原包哈希及声束不重叠核查见 [逐次核验](summary.json)。

## 复现

使用同一份 [T2 录包与快照](../t2-fixture-speed-profile-20261210/README.md)，从仓库根目录运行。这里的逐帧打点是理想源时钟，并未把 Python 串行处理时间算作实机收发成绩。

```bash
source /opt/ros/humble/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
raw=evidence/phase3/t2-fixture-speed-profile-20261210
old=evidence/phase3/t2-continuous-correction-20261210
out=$(mktemp -d)
for id in 01 04; do
  python3 "$old/replay-backtracking.py" "$raw/cloud-$id" "$out/base-$id"
  python3 stage3/t2_acoustic_subsweep.py "$raw/cloud-$id" "$out/base-$id" \
    "$out/recovery-$id" --rolling --whole-task --stale-recovery
  python3 stage3/replay_t2_fixture_inertial.py "$raw/cloud-$id" "$out/base-$id" \
    "$out/base-$id-scored" --white-gyro-fixture --continuous-map-xy --evaluate-truth
  python3 stage3/replay_t2_fixture_inertial.py "$raw/cloud-$id" "$out/base-$id" \
    "$out/recovery-$id-scored" --packet-summary "$out/recovery-$id/summary.json" \
    --white-gyro-fixture --continuous-map-xy --evaluate-truth
  python3 stage3/replay_t2_fixture_inertial.py "$raw/cloud-$id" "$out/base-$id" \
    "$out/recovery-$id-no-truth" --packet-summary "$out/recovery-$id/summary.json" \
    --white-gyro-fixture --continuous-map-xy
  cmp "$out/recovery-$id-scored/xy.csv" "$out/recovery-$id-no-truth/xy.csv"
done
```
