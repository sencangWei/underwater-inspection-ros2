# 20261221 统一 stage3_map frame 宽域基线与 3 组重复 A/B

状态：completed
最后验证：2026-12-21

## 问题与假设

- 要验证的问题：在稳定的 GPU/仿真环境下，先跑一次不带 Echo 统一模式的宽域基线，再用 3 组完整宽域配对运行比较默认链路（A）与统一 `stage3_map` frame 链路（B）。
- 假设：统一 frame 修正不应改变任务完成率和安全合同；它应减少默认 RTAB `map→odom` 的异常航向/位置尖峰，并让 Echo 修正进入同一个 `stage3_map` 轨迹；仿真 tracking_loss 仍有随机波动，需要区分 run-to-run 波动与修正本身的增益。
- 真值只用于离线评分，在线链路不使用真值。

## 实验条件

- 分支：`feat/b0-echo-omniscan3d-sonar`；基线提交 `78e6194`；
- 共同配置：宽域多目标巡检、原速 1×（不调速）、`echo_omniscan3d`、`--sonar-factors on`、工业 IMU、calibrated 协方差、`--octomap-raytracing`、`--record-truth`；
- A（default）：`--wide-survey`；
- B（unified）：`--wide-survey --echo-pose-graph-feedback`，统一 TF 参数为默认 `echo_weight=0.5`、两源差异门限 0.15 m / 0.03 rad、源门限 0.4 m / 0.05 rad、RTAB 单步跳变门限 0.05 m / 0.03 rad；
- 评分：对每个 run 取 `/stage3/provisional/odometry`、`/stage3/live_tf` 的 canonical `stage3_map→stage3_odom` 和 `/bluerov2/odometry` 真值；raw 与 mapcorr 共用 raw 前 120 s 的同一相似变换对齐；xy/yaw 使用该对齐，z 使用前 120 s 中位偏移；同时报告 raw 本身和 mapcorr 相对 raw 的修正差值，避免把不同 run 的 raw 漂移差异混入修正效果；
- 只有 `completed=true` 的运行进入统计。仿真失败轮（`Stonefish -11`、`survey_clock_watchdog` 或 tracking_loss 恢复超时）不纳入统计。

## 失败轮记录

- 基线尝试：`uf_baseline_01..06` 均因仿真环境失败（`not_ready_before_start_deadline`、tracking_loss 恢复超时、Stonefish `-11` / `clock_stale_or_regressed`）；`uf_baseline_07` 完整完成并作为基线；
- 配对重试：pair2 default 第一次 `uf_ab_default_02_failed` 为 Stonefish `-11`，重跑 `uf_ab_default_02b` 完成；pair3 default 第一次 `uf_ab_default_03_failed` 为 Stonefish `-11`，重跑 `uf_ab_default_03b` 完成；3 个 unified 运行均首次完成；
- 所有失败轮保留为 `_failed` 目录，不纳入统计。

## 基线（`uf_baseline_07`）

- `completed=true`，44 次 tracking_loss 全部恢复，任务时长 228.8 s；
- raw：xy RMSE 13.36 cm、max 24.38 cm、end 24.02 cm；yaw RMSE 0.246°、max 0.539°、end 0.298°；
- 默认 RTAB mapcorr：xy RMSE 12.79 cm、max 37.52 cm、end 7.18 cm；yaw RMSE 0.625°、max 2.724°、end 0.404°；
- 结论：基线链路可完成；默认 RTAB 修正本身在长程上会出现明显位置/航向尖峰（max 37.5 cm / 2.72°）。

## 3 组配对 A/B

| 配对 | run | completed | tracking_loss | raw xy RMSE | mapcorr xy RMSE | mapcorr xy max | mapcorr xy end | mapcorr yaw RMSE / max | mapcorr z RMSE |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | default_01 | true | 61 | 5.41 cm | 7.16 cm | 31.94 cm | 3.05 cm | 0.577° / 2.742° | 3.15 cm |
| 1 | unified_01 | true | 59 | 6.13 cm | **4.79 cm** | **9.09 cm** | 4.10 cm | **0.265° / 0.677°** | 1.73 cm |
| 2 | default_02b | true | 28 | 4.27 cm | 5.21 cm | 22.44 cm | 3.06 cm | 0.495° / 2.625° | 2.59 cm |
| 2 | unified_02 | true | 36 | 5.97 cm | **3.71 cm** | **7.08 cm** | 1.70 cm | **0.435° / 0.858°** | 1.11 cm |
| 3 | default_03b | true | 40 | 5.96 cm | 7.00 cm | 18.38 cm | 3.29 cm | 0.440° / 2.795° | 2.44 cm |
| 3 | unified_03 | true | 45 | 6.95 cm | **5.98 cm** | **12.76 cm** | 10.59 cm | 0.754° / 1.766° | 0.98 cm |

聚合（均值 ± 样本标准差）：

| 指标 | default | unified | 配对差（unified − default） |
|---|---:|---:|---:|
| mapcorr xy RMSE | 6.46 ± 1.08 cm | **4.83 ± 1.14 cm** | **−1.63 ± 0.68 cm** |
| mapcorr xy max | 24.25 ± 6.96 cm | **9.64 ± 2.88 cm** | **−14.61 ± 8.64 cm** |
| mapcorr xy end | 3.13 ± 0.14 cm | 5.46 ± 4.60 cm | +2.33 ± 4.47 cm |
| mapcorr z RMSE | 2.73 ± 0.37 cm | 1.27 ± 0.40 cm | −1.45 ± 0.03 cm |
| mapcorr yaw RMSE | 0.504 ± 0.069° | 0.485 ± 0.248° | −0.019 ± 0.315° |
| mapcorr yaw max | 2.721 ± 0.087° | **1.100 ± 0.584°** | **−1.620 ± 0.533°** |
| mapcorr yaw end | 0.451 ± 0.345° | 0.633 ± 0.571° | +0.181 ± 0.644° |
| tracking_loss 次数 | 43.0 ± 16.7 | 46.7 ± 11.6 | +3.7 ± 5.1 |
| 任务时长 | 229.1 ± 5.8 s | 230.9 ± 3.5 s | +1.8 ± 4.0 s |

### 同一 run 内修正量（mapcorr − raw）

由于 3 组中 raw 本身也有明显 run-to-run 差异（raw xy RMSE default 5.21 ± 0.86 cm vs unified 6.35 ± 0.53 cm；raw yaw RMSE 0.252° vs 0.449°），上表的绝对 mapcorr 差异也包含不同 run 的 raw 漂移差异。同一 run 内 mapcorr 相对 raw 的变化更能反映修正本身：

| 指标（mapcorr − raw） | default | unified | unified − default |
|---|---:|---:|---:|
| xy RMSE | +1.24 ± 0.44 cm | **−1.52 ± 0.66 cm** | **−2.77 ± 0.66 cm** |
| xy max | +12.57 ± 7.36 cm | **−2.67 ± 1.00 cm** | **−15.24 ± 7.84 cm** |
| xy end | −6.42 ± 3.54 cm | −5.48 ± 1.96 cm | +0.94 ± 5.50 cm |
| yaw RMSE | +0.252 ± 0.047° | +0.036 ± 0.083° | −0.216 ± 0.056° |
| yaw max | +2.220 ± 0.290° | +0.146 ± 0.127° | −2.074 ± 0.166° |
| z RMSE | −0.31 ± 0.67 cm | +0.09 ± 0.07 cm | +0.40 ± 0.60 cm |

- 默认 RTAB 修正 3 组都让 xy RMSE 变差（+0.94～+1.75 cm），且带来 2.6°～2.8° 级航向尖峰；
- 统一 frame 修正 3 组都让 xy RMSE 比 raw 变好（−0.97～−2.26 cm），xy max 也略优于 raw（−2.67 ± 1.00 cm），航向基本不变（仅 +0.036 ± 0.083°）；
- 统一 frame 的末端 xy 与 raw 相比改善 5.48 ± 1.96 cm，但相对默认 RTAB 的末端 xy 优势不稳定（+0.94 ± 5.50 cm）。

## 统一节点运行统计（3 个 unified 运行）

| 项目 | pair1 | pair2 | pair3 |
|---|---:|---:|---:|
| Echo 帧数 / 关键帧 | 2411 / 475 | 2349 / 457 | 2408 / 472 |
| 选中回环 / 优化次数 | 132 / 132 | 144 / 144 | 151 / 151 |
| Echo 修正发布 / 门限拒绝 / 解码错误 | 475 / 0 / 0 | 456 / 0 / 0 | 471 / 0 / 0 |
| 统一 TF 发布次数 | 4789 | 4663 | 4775 |
| source_counts rtab_only / fused | 3212 / 1577 | 3091 / 1572 | 3142 / 1633 |
| RTAB 单步跳变保持次数 | 555 | 1038 | 600 |
| 源合理性拒绝 / stale Echo | 0 / 0 | 0 / 20 | 0 / 0 |
| 最大两源差异（平移 / 航向） | 0.099 m / 0.0025 rad | 0.110 m / 0.0178 rad | 0.082 m / 0.0049 rad |
| pilot feedback 改变行 / 总行 | 446 / 467 | 438 / 456 | 450 / 467 |
| feedback 最大 xy 修正 | 0.062 m | 0.095 m | 0.159 m |

- 3 组统一运行都完整完成，tracking_loss 均恢复，任务时长差异在仿真波动范围内；
- 源合理性门限没有触发（0 次），RTAB 单步跳变门限每轮挡住 555～1038 次瞬态坏步进，说明它在长程宽域里实际起作用；
- 最大两源差异在 8.2～11.0 cm、0.14°～1.02°，均在 0.15 m / 0.03 rad 的分歧门限内，实际主要是 RTAB-only 与 fused 按预期切换。

## 结论

- 是否采纳：**保留统一 `stage3_map` frame 实现为显式开关；本轮默认链路不变。**
- 原因：3 组完整宽域配对中，统一 frame 的 mapcorr 相对 raw 在 xy RMSE（−1.52 ± 0.66 cm）和 xy max（−2.67 ± 1.00 cm）上稳定改善，且消除了默认 RTAB 的 2.6°～2.8° 航向尖峰；默认 RTAB 修正反而 3/3 都让 xy RMSE 变差；
- 局限：绝对精度对比受 run-to-run raw 漂移差异影响，末端 xy 相对默认 RTAB 不稳定；tracking_loss 在 unified 略多 3.7 ± 5.1 次，属于仿真波动，但仍需注意；
- 当前实现仍是 TF/修正级统一，未把 Echo 回环写入 RTAB/SVIn2 图或重融地图；下一阶段应优先用这套统一 frame 重建新布局 planning volume 和动态 Nav2 闭环，并在更多长跑上重复确认。

## 复现

```bash
# 基线（宽域，原速 1x）
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_baseline_07 219 --wide-survey

# 3 组配对：A 默认链路，B 统一 stage3_map frame
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_default_01 212 --wide-survey
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_unified_01 213 --wide-survey --echo-pose-graph-feedback
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_default_02b 220 --wide-survey
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_unified_02 215 --wide-survey --echo-pose-graph-feedback
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_default_03b 224 --wide-survey
bash .local/run_echo_short_opts.sh B0_live_opti_echo_omniscan3d_uf_ab_unified_03 217 --wide-survey --echo-pose-graph-feedback

# 离线评分与聚合
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -w /home/awei/underwater-inspection-ros2 \
  rov-b0:175 bash .local/stage4_paper_run.sh \
  python3 experiments/replays/score_unified_frame_ab.py \
  --manifest evidence/phase4/unified_frame_ab_manifest_20261221.json \
  --summary evidence/phase4/unified_frame_ab_repeats_20261221.json
```

## 证据路径

- 聚合摘要：`evidence/phase4/unified_frame_ab_repeats_20261221.json`
- 运行清单：`evidence/phase4/unified_frame_ab_manifest_20261221.json`
- 评分脚本：`experiments/replays/score_unified_frame_ab.py`
- 基线运行：`evidence/phase3/B0_live_opti_echo_omniscan3d_uf_baseline_07`
- 3 组配对运行：`B0_live_opti_echo_omniscan3d_uf_ab_default_01` / `..._uf_ab_unified_01`、`..._uf_ab_default_02b` / `..._uf_ab_unified_02`、`..._uf_ab_default_03b` / `..._uf_ab_unified_03`
- 失败轮目录保留为各 run 的 `_failed` 目录，不纳入统计
