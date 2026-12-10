# B0 720p 原速 · 每眼特征上限对照 · 2026-12-10

4090D 上顺序运行 B0 #113 / #114，均为原生 1280×720 双目、1×、SVIn2 反馈。原生解析的 `maxNoKeypoints` 是每个相机检测器的上限，不保证留下同等数量的已初始化地图点。两臂显式启用同一冻结 3 关键帧、最多 4 迭代、50 Hz IMU、精确配对立即分发配置及每眼特征诊断。只比较 160 与 120，不降相机分辨率、频率、时效门或改用真值。两次均为完整封包的失败档。原始 bag 在云机数据盘，以下为控制端只读证据副本。

| 运行，每臂 1 次 | 采集实测墙钟倍率 | 双目齐备至位姿中位 / P95 | 样本替换前有效旧值最大年龄 | 每目已初始化地标匹配中位 | 结果 |
| --- | ---: | ---: | ---: | ---: | --- |
| #113，160 | 0.9991× | 95.53 / 109.47 ms | 280 ms | 59 / 53 | 控制尚在手动段，位姿过期停止 |
| #114，120 | 0.9994× | 85.06 / 101.34 ms | 260 ms | 43 / 45 | 控制尚在手动段，位姿过期停止 |

[160 时效](B0_svin2_hold_smoke_113_failed/latency_audit.json) · [120 时效](B0_svin2_hold_smoke_114_failed/latency_audit.json) · [160 视觉支撑](B0_svin2_hold_smoke_113_failed/visual_audit.json) · [120 视觉支撑](B0_svin2_hold_smoke_114_failed/visual_audit.json)

结果不改默认，不外推浑水场景。日志在同序号的失败目录，分别有 `run.log`、`pilot.jsonl`、`summary.json` 和配置快照。可从同一 GPU 原速命令重跑，只在候选臂加 `--demo-keypoint-limit 120`，两臂均传 `--demo-estimator-budget --trace-visual-support`。既有 `STAGE2_PUBLISH_COVARIANCE` 路径已绕开 10 Hz 浮点重复限频，调高 YAML 发布频率不是当前修复。原生 `publishImuPropagatedState` 开关也不直接用，因为它会与当前优化帧对应的质量/协方差接口冲突。

参数变更来源为本仓库 SVIn2 BRISK 的每目预算。开源参考只能支持限特征的做法，不能支持照搬具体数字。更长线的低时延结构参考为优化和高频惯性预测分别发布。预测需带原优化锚点和真实 IMU 源戳、有效协方差及失效保护，不把预测时间当成新的视觉校正时间。 [OpenVINS 特征配置](https://docs.openvins.com/structov__msckf_1_1VioManagerOptions.html) · [OpenVINS 源码](https://github.com/rpng/open_vins/blob/93adc241390d13e99232652cf05cbe18a93c7bea/ov_msckf/src/state/Propagator.cpp#L140-L265) · [OKVIS2](https://github.com/ethz-mrl/okvis2)
