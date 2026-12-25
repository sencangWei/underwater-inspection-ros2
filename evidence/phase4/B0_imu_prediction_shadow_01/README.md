# B0 原生 720p 高频惯性预测 · 2026-12-10

优化器继续发布原始图优化位姿。新增的独立观测流在每条真实 IMU 到达时，从最近一次通过原质量门的优化状态及其陀螺、加计偏置传播。使用源时间和 SVIn2 原本的 IMU 积分，不重打优化位姿时间戳。两条通道分开的做法参考 OKVIS2 和 OpenVINS，状态定义、积分及 ROS 接口沿用本项目自己的版本。 [OKVIS2 输出说明](https://github.com/ethz-mrl/okvis2#outputs-and-frames) · [OpenVINS 传播](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/state/Propagator.cpp)

预测输出始终带 `control_valid=false`。未接控制器、地图或现有反馈路由。原优化位姿 250 ms 控制准入不变。预测样本超过 250 ms 惯性传播区间、IMU 连续采样间隙超过 30 ms、时钟回退或优化锚无效时不会继续传播。这两项是诊断选值，不是实机标定。发布时的锚龄单独核算，不把传播区间等同于新鲜度。上游仅替换 ROS 封装目标文件，未改优化器库。 [独立构建](../../../stage2/build_imu_prediction_shadow.py) · [构建证明](prediction-build.json)

| 验证 | 原生清晰度 | 结果 |
|---|---|---|
| #120 密封包，仅回放传感器，按原速输入负载 | 1280×720 | 1544 条诊断样本，49.97 Hz，发布时 IMU 源龄 P95 10.00 ms，最长连续 30.88 s。后续同戳优化位置差 P95 5.43 mm，不是独立精度。 |
| #121 4090D 原速现场，控制仍走原优化位姿 | 1280×720 | 336 条预测，49.70 Hz，IMU 源龄 P95 10.00 ms。其中 6 条发布时锚龄超过 250 ms，审计拒绝；最长连续合格 1.66 s。 |

#121 的 Bar30 还新鲜，但最后可用优化位姿超过既有控制时效，按原保护终止。没有进入 10 秒连续锁点，不能报 720p 原速闭环或 T5 估计闭环通过。需要传播与原优化状态一致的联合协方差，并核对 DDS 到控制器实际取样时的时效和校正跳变，之后才能单独验证预测能否接管。 [同包回放审计](shadow-audit.json) · [#121 原速审计](live121/shadow-audit.json) · [#121 失败记录](live121/pilot.jsonl) · [封存包摘要](live121/summary.json)

回放命令和配置随本目录保留。本地密封证据位于 `.local/fast-blocker-runs-20261210/B0_svin2_hold_smoke_121_failed`（原始 SQLite SHA-256 `b16299b0a0bffc0084f8ed7952d47273e34e50cb48895be512723e4c18ae7066`），云端原路径 `/var/tmp/rov-b0-prediction121.FU1pVc`。#121 为轻录包，双目实际工作而仅不录两路大图；CameraInfo、优化输出、预测、IMU、压力和仅用于评测的真值均保留。请用 `experiments/audits/audit_svin2_prediction.py` 对封存目录重算。
