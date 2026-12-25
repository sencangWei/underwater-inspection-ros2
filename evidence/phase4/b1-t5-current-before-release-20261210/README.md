# 来流中松杆真值控制复验 · 2026-12-10

B1 0.30 m/s 东向恒流在启动支撑释放前开启，不是锁点后才注入的 B1 #11/#12。T5 复用阶段一的同一随机种子和速度、流向曲线，从任务开始以**仿真源钟**按 10 Hz 更新。按实际桥回执核对，松杆之前 45 条有效流速回执，速度 **0.233–0.300 m/s**、流向 **90.0–123.9°**（NED 去向角）。所有试次是脚本手柄、100 Hz 物理、无渲染、真值控制对照，非 H3、非 SVIn2、非人工操作验收。留存失败原包，从独立录包的 Joy 边沿和 Stonefish 真值源戳做后验评分。

| 试次 | 对照 | 结果与证据 |
| --- | --- | --- |
| B1 #21 | 默认全积分重置 | 5 秒制动超时。末次手动至锁点横推 **−30.51 → −9.92 N**，横向目标速度始终为 0。 [评分](B1_truth_hold_physics_21_failed.json) |
| B1 #22 | 既有近零仅阻尼保护 | 仍 5 秒制动超时。末次滤波速度 0.0695 m/s，高于 0.05 m/s。 [评分](B1_truth_hold_physics_22_failed.json) |
| B1 #23/#24 | 松杆时保留零目标侧移积分，清除其余控制历史 | 两次完成，制动至回拉 **2.015 ± 0.021 s**。10 秒真值保持窗口峰值 **4.903 ± 0.019 cm**，10 秒时 **1.088 ± 0.003 cm**（样本标准差，n=2）。#23 横推 **−30.62 → −30.61 N**。实际松杆约 0.242–0.243 m/s，不计正式 H3。 [#23](B1_truth_hold_physics_23.json) · [#24](B1_truth_hold_physics_24.json) |
| T5 #21 | 默认全积分重置 | 所有 **96/96** 请求收到同值实际应用回执。制动超时，末次滤波速度 **0.0865 m/s**。 [评分](T5_truth_hold_physics_21_failed.json) |
| T5 #22 | 只在松杆保留侧移积分 | **241/241** 回执，约 **1.59 s** 结束制动采样并进回拉，末次滤波 **0.0235 m/s**。回拉第一步横向速度指令仅 0.000095 m/s，重置却使横推 **−15.84 → +2.07 N**。未进保持，停机时控制反馈距锁点 **0.155 m**。 [评分](T5_truth_hold_physics_22_failed.json) |
| T5 #23 | 松杆及近零第一步回拉分别保留侧移积分 | **241/241** 回执，约 **1.59 s** 结束制动采样，回拉首步横推 **−15.89 → −15.79 N**。仍未进保持，停机时控制反馈距锁点 **0.134 m**。 [评分](T5_truth_hold_physics_23_failed.json) |

B1 排除了单纯降低制动积分的做法，并复现了松杆重置丢掉侧流抵消力的原因。T5 验证同一修复可以先刹住，但消除两处推力跳变后，回拉仍无法持续收敛，不能把它算成锁点成功。#22/#23 同为回拉阶段不能收敛、24 秒触发 `did_not_hold_for_10s_before_smoke_deadline`，不反复扫参数。后续需从同源戳实测推力估计变流的持续外力、核对相位滞后和限幅，再做 T5 关/开对照。环境输入只用于仿真扰动，不馈给控制。**默认参数、0.05 m/s 制动阈值、300 ms 稳定判据、5 秒超时、接触/反馈保护都不改。** [参数和变更来源](changes.md)

## 复跑

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
python3 stage4/run_b0_hold_smoke.py --physics-only --case B1 --sequence 31 --domain 215
python3 stage4/run_b0_hold_smoke.py --physics-only --case B1 --sequence 32 --domain 215 --carry-crossflow-integral
python3 stage4/run_b0_hold_smoke.py --physics-only --case T5 --sequence 31 --domain 215
python3 stage4/run_b0_hold_smoke.py --physics-only --case T5 --sequence 32 --domain 215 --carry-crossflow-integral
python3 stage4/run_b0_hold_smoke.py --physics-only --case T5 --sequence 33 --domain 215 --carry-crossflow-integral --carry-crossflow-return
python3 experiments/audits/audit_pre_release_flow.py evidence/phase4/B1_truth_hold_physics_32 --out /tmp/b1-32-physical-score.json
```

原始记录位于每份评分 `run` 指向的 `evidence/phase4/<run>/`，保留 `pilot.jsonl`、`run.log`、`config_snapshot` 和 `raw`，失败保留 `_failed` 后缀。T5 #23 在参考变流生效约 24 秒后停机，不混入 B1 统计。这个真值对照不能交接给估计反馈联动，后续仍须在原速估计器可用、算法及真实设备资格成立时重测。
