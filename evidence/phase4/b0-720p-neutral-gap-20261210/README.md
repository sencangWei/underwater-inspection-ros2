# B0 原生 720p、1× 单拍悬停保护 · 2026-12-10

4090D #118 保持左右目与 SVIn2 都为 1280×720、原速、SVIn2 反馈、原 250 ms 位姿时效上限。运行只在短时过期时发送一拍零水平和零偏航的命令，保留独立新鲜 Bar30 下的浮力补偿。只有更新且有效的同历元位姿和新鲜 Joy 允许恢复。未读取真值反馈，真值只留在评测原包。

实际出现四次这种短暂停推，其中三次收到更新的有效位姿后在约 20 ms 恢复。本次运行完成松杆切换并进入刹车，但第四次到下一控制周期仍无有效新位姿，按保护终止，没有进入 10 秒连续保持。单拍处置不是估计器提速，不能报原速定位或锁点通过。 [控制记录](B0_svin2_hold_smoke_118_failed/pilot.jsonl) · [评分](B0_svin2_hold_smoke_118_failed/hold_score.json) · [封包摘要](B0_svin2_hold_smoke_118_failed/summary.json) · [双目原始分辨率](B0_svin2_hold_smoke_118_failed/stereo_audit.json) · [位姿时序](B0_svin2_hold_smoke_118_failed/latency_audit.json)

相机精确配对 10.00 Hz。7.3 秒任务窗口对应 7.297 秒墙钟，完整配对到原生位姿 P95 为 105.35 ms。最后一条补位在路由审计中和终止发生于同一仿真源钟刻度，但未在控制器作决定前被接纳。这不能证明物理相机掉帧，短期可复查同一时刻的 DDS 消费顺序，长期仍需独立的惯性预测源。

实验开关 `--demo-pose-gap-neutral` 默认关闭，只允许 B0 原生 720p、1×、精确状态配对的实验入口。可从 [4090D 原速跑法](../../../stage4/720p_gpu_handoff.md) 复跑，在原命令上加 `--demo-estimator-budget --demo-pose-gap-neutral`，为新运行分配独立序号和 DDS 域。`--evidence-root` 只选择原包写入位置，不影响运行。#118 使用云端 `/var/tmp/rov-b0-pose-guard-118.29kh0M`，另在本地压缩归档为 `.local/b0-720p-guard-raw.MJhtwK/B0_svin2_hold_smoke_118_failed.tar.zst`（72 MiB，SHA-256 `49774843fa46c9adda610c5be3e685f3f1edb775c2c094564a7089e1ed2e91e2`）。原包不提交 Git。
