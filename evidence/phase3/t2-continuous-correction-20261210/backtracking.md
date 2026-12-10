# T2 声呐支持空档二次排查

**#04 的最大更新空档从 6.50 秒缩到 5.00 秒，#01 的 7.70 秒没有缩短。** 只在原配准、多起点及旧重试都找不到有界收敛解时，尝试在原速度和平移域内回退步长。每步以同一训练回波重算稳健代价，对缺少匹配的点计入惩罚，不能靠减少匹配使代价变好。判断收敛仍看未缩小的原始步长，最终仍走相同的角度留出、双向秩、歧义、IMU 航向扰动和龄期检查。没有用真值、变化的扫描配置或放宽秩来获得这次改善。

| 案例与对照 | 最大更新间隔 | 已有支持后最大年龄 | 连续输出全段 RMS / 终点 | 最大 20 ms 单步 |
| --- | ---: | ---: | ---: | ---: |
| #01 · 11 条原设置 → 回退重试 | 7.70 → 7.70 s | 8.37 → 8.37 s | 0.320 / 0.562 m，不变 | 0.0094 m，不变 |
| #04 · 11 条原设置 → 回退重试 | 6.50 → 5.00 s | 7.38 → 5.88 s | 0.300 / 0.397 → 0.292 / 0.386 m | 0.0107 → 0.0101 m |

从原始声束算出的 #04 +33.59 s 位移在独立真值事后复核中误差为 **0.995 cm**。留出平面 RMS 1.48 cm，双向速度秩比约 0.313 / 0.399。随后由于相邻扫描不可重复使用，接纳位置改为 +33.59 / +36.59 s，替代旧 +35.09 / +38.09 s 的两条，整段仍是 11 条而非增添两条“独立量测”。该段有新鲜标志的输出由 1212 增至 1288 条，但全段含起步的最长不新鲜片段仍为 5.38 s。变更首次到达以前，输出逐帧相同。#04 +32.09 s 和 #01 +21.79 s 依旧无法收敛。#01 +20.49 s 的秩比低于原门槛，两方向约 0.213 / 0.196，没有触发重试。 [分包记录](backtracking-comparison.json)

这轮针对声束配准的一部分失配，没有在实时 ROS 队列内测量额外计算开销，不进入 DDS 或控制，不视为解决 T2。10 条回放下的 #01 回归仍保留在[连续输出总报告](README.md)。

## 同包复跑

仍须原 [数据及快照](../t2-fixture-speed-profile-20261210/README.md)，以下选取新输出目录。

```bash
source /opt/ros/humble/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
e=evidence/phase3/t2-continuous-correction-20261210
s=evidence/phase3/t2-fixture-speed-profile-20261210/cloud-04
python3 "$e/replay-backtracking.py" "$s" /tmp/t2-backtracking-04-new
python3 stage3/replay_t2_fixture_inertial.py "$s" /tmp/t2-backtracking-04-new \
    /tmp/t2-backtracking-04-inertial-new --white-gyro-fixture --continuous-map-xy --evaluate-truth
```

源包 #01/#04 各只做一次开关对照。对比脚本为 `audit-backtracking.py`，单测输出保存为 `tests-backtracking.log`。未改变现有默认。
