# 20261225 全传感器 SonarScan 话题路径 A/B（短程，原速 1×）

## 问题

在线映射云节点 `stage3/live_opti_acoustic_cloud.py` 默认直接订阅 Stonefish 原始 Image 并自行解码，换声纳或新增传感器要改核心解码代码，与“核心只吃 `SonarScan`、传感器只换配置/适配器”的分层目标不符。本轮验证：adapter 发布标准 `b0_msgs/SonarScan`，云节点所有传感器只订阅 SonarScan 的路径，在功能、计数、延迟和真值精度上是否与 raw Image 路径等价。

## 本轮配套改动

- `configs/sensors/*.yaml` 每个 sensor 增加 `sensor_id` 与 `scan_topic`；
- `echo_profile()` / `omni_profile()` 由 YAML 构造 `SensorProfile`（不再硬编码几何），`echo_node` 默认 scan topic 从 YAML 读；
- 坐标系契约统一为 body FLU（x 前 / y 左 / z 上，与 stage3 odometry 同基准），`frame_id` = `b0_base_link_flu`；
- 云节点新增 `scan_matches_spec()`（sensor_id/frame_id/beams/bins/FOV/量程/mount 不符即拒绝并计入 `*_profile_rejected`）、`scan_body_points()`、`omni_scan()` 与 `--scan-topics`（按 YAML `scan_topic` 订阅全部 layout 传感器）；
- `run_b0_live_opti_acoustic.py` 新增 `--sonar-scan-topics`：云节点加 `--scan-topics`，并自动启动 `echo_node` + `omni_node` 发布端；
- `echo_node` / `omni_node` summary 增加 `publish_ms_p50/p95/max`（序列化+发布耗时）；
- 黄金等价测试 `tests/b0/test_sonar_scan_equivalence.py`：同帧 Image 两条路径 body 点云 1e-4 m 内一致（Echo + Omni port/stbd），profile 不匹配被拒。

## 配置与对比组

- 共同配置：原速 1×、默认短程 box-facing multiview 路线（任务 60 s）、`--sonar-profile echo_omniscan3d`、`--octomap-raytracing`、`--record-truth`、工业 IMU、默认 `--sonar-factors on`、`B0_RAW_MODE=e`（raw 留存 `/mnt/e/B0-raw/<run>`）。
- 唯一变量：B 臂追加 `--sonar-scan-topics`（A 臂不传，走默认 raw Image）。
- 3 对配对（domain 227–232）：
  - pair1: `..._scan_ab_short_image_01` ↔ `..._scan_ab_short_scan_01`
  - pair2: `..._scan_ab_short_image_02` ↔ `..._scan_ab_short_scan_02`
  - pair3: `..._scan_ab_short_image_03` ↔ `..._scan_ab_short_scan_03`
- 冒烟先导轮：`..._scan_topics_smoke_01`（`B0_RAW_MODE=discard`，completed，口径一致）。

## 结果

### 完成度与云节点计数（3 对）

| 臂 | run | completed | loss/recovery | Echo recv/integ/endpoints | Omni port recv/integ | Omni stbd recv/integ | fused | profile_rejected |
|---|---|---|---:|---:|---:|---:|---:|---:|
| A image | `_image_01` | ✅ | 0/0 | 679 / 529 / 57,137 | 680 / 77 | 681 / 131 | 94 | 0 |
| B scan | `_scan_01` | ✅ | 0/0 | 689 / 529 / 58,716 | 690 / 78 | 691 / 133 | 95 | 0 |
| A image | `_image_02` | ✅ | 0/0 | 679 / 531 / 57,737 | 679 / 77 | 682 / 133 | 94 | 0 |
| B scan | `_scan_02` | ✅ | 0/0 | 686 / 530 / 58,618 | 686 / 79 | 688 / 131 | 95 | 0 |
| A image | `_image_03` | ✅ | 0/0 | 686 / 530 / 58,975 | 687 / 96 | 687 / 131 | 95 | 0 |
| B scan | `_scan_03` | ✅ | 0/0 | 683 / 527 / 58,299 | 684 / 79 | 686 / 132 | 95 | 0 |

- B 臂每个发布端 summary 的发布帧数与云节点 `received` 逐轮完全相等（Echo 689/686/683、Omni port 690/686/684、stbd 691/688/686），解码错误 0、时间戳回归 0、`profile_rejected` 0。
- 端点数和融合帧数与 A 臂同量级（短程内运行波动范围内）。

### 真值精度（`experiments/audits/audit_b0_trajectory_truth.py`，3 对）

| 指标（m） | A image 均值 ± 标准差 | B scan 均值 ± 标准差 | 配对差 B−A 均值 ± 标准差 |
|---|---:|---:|---:|
| ATE（对齐） | 0.021 ± 0.006 | 0.016 ± 0.003 | −0.005 ± 0.009 |
| ATE（锚定） | 0.062 ± 0.010 | 0.033 ± 0.019 | −0.029 ± 0.015 |
| ATE max | 0.047 ± 0.010 | 0.037 ± 0.010 | −0.010 ± 0.019 |
| RPE-1s | 0.0060 ± 0.0010 | 0.0057 ± 0.0006 | −0.0003 ± 0.0015 |
| z RMSE | 0.025 ± 0.015 | 0.015 ± 0.003 | −0.010 ± 0.014 |

单轮明细：pair1 A 0.028/0.068 vs B 0.013/0.026；pair2 A 0.016/0.068 vs B 0.019/0.055；pair3 A 0.019/0.051 vs B 0.015/0.019（对齐/锚定 ATE）。方向不一致（pair2 aligned scan 略差），差异均在运行波动内。

### 延迟开销（B 臂 adapter summary）

- Echo：decode P50/P95 ≈ 0.33 / 0.54 ms，publish（含 float32 转换+发布）P95 ≈ 0.43 ms；
- Omni 每侧：decode P50/P95 ≈ 4.0–4.3 / 5.2–5.7 ms，publish P95 ≈ 0.3 ms；
- 任务时长与 A 臂一致（60 s 路线），无超时/进程失败（`process_exit` 全 0）。

### 宽域 A/B（1 对，原速 1×）

- 条件：`.local/run_echo_wide_opts.sh`（`--wide-survey --octomap-raytracing --record-truth`，domain 210–212），其余同短程；唯一变量 `--sonar-scan-topics`。
- `..._wide_image_01` 在任务约 167 s 时因仿真路线撞 `storage_crate`（`run_failed: scene_contact`，与扫描话题无关）失败，作废并重跑为 `..._wide_image_02`；`..._wide_scan_01` 与重跑的 image 臂均完成。

| 项目 | A: raw Image (`_wide_image_02`) | B: 全 SonarScan (`_wide_scan_01`) |
|---|---:|---:|
| completed / capture_complete | ✅ / ✅ | ✅ / ✅ |
| tracking_loss / recovery | 0 / 0 | 0 / 0 |
| Echo recv / integ / endpoints | 2,252 / 2,234 / 260,311 | 2,257 / 2,234 / 261,598 |
| Omni port recv / integ / endpoints | 2,254 / 1,494 / 75,438 | 2,259 / 1,579 / 82,998 |
| Omni stbd recv / integ / endpoints | 2,254 / 1,560 / 76,401 | 2,260 / 1,551 / 79,265 |
| fused_published / optical_frames | 319 / 388 | 319 / 383 |
| ATE 对齐 / 锚定 / max（m） | 0.144 / 0.186 / 0.205 | 0.080 / 0.123 / 0.128 |
| RPE-1s / z RMSE（m） | 0.005 / 0.006 | 0.004 / 0.014 |
| 真值路径长度（m） | 31.7 | 31.6 |

- B 臂每个发布端帧数与云节点 `received` 相等（Echo 2,257、port 2,259、stbd 2,260），解码错误 0、时间戳回归 0、`profile_rejected` 0。
- Adapter 开销（宽域 B 臂）：Echo decode P95 0.55 ms、publish P95 0.43 ms；Omni 每侧 decode P95 5.6–6.2 ms、publish P95 0.33–0.38 ms；任务时长与 A 臂一致。
- 单对结果：scan 臂 ATE 对齐 8.0 cm vs image 14.4 cm、锚定 12.3 vs 18.6 cm，z RMSE 1.4 cm vs 0.6 cm；方向与短程 3 对大体一致但 z 略差，样本仅 1 对，不能宣称提升。

## 结论

- 全传感器 SonarScan 话题链路在短程 3 对 + 宽域 1 对（原速 1×）条件下**功能等价**：全部完成、0 tracking_loss/recovery、发布帧数=收帧数、0 拒绝、端点/融合点数同量级；真值 ATE/RPE 未见退化（短程均值略低、宽域单对也略低，但样本小、方向不完全一致，不宣称提升）。
- 默认路径**不切换**：`live_opti_acoustic_cloud.py` 默认仍是 raw Image；新路径由 `--sonar-scan-topics` 显式开启，保留回滚。
- 未做：宽域多轮重复（当前 1 对）、runner 里 `--sonar-profile == 'echo_omniscan3d'` 分支拆解、bringup 配置化。

## 复现命令

```bash
# A 臂（raw Image，默认）
B0_RAW_MODE=e bash .local/run_echo_short_opts.sh \
  B0_live_opti_echo_omniscan3d_scan_ab_short_image_01 227

# B 臂（全 SonarScan 话题）
B0_RAW_MODE=e bash .local/run_echo_short_opts.sh \
  B0_live_opti_echo_omniscan3d_scan_ab_short_scan_01 228 --sonar-scan-topics

# 真值审计（需挂载 E 盘 raw）
docker run --rm --network none \
  -v "$PWD:/home/awei/underwater-inspection-ros2" \
  -v /mnt/e/B0-raw:/mnt/e/B0-raw:ro \
  -w /home/awei/underwater-inspection-ros2 rov-b0:175 \
  bash .local/stage4_paper_run.sh python3 experiments/audits/audit_b0_trajectory_truth.py \
  evidence/phase3/B0_live_opti_echo_omniscan3d_scan_ab_short_image_01 \
  evidence/phase3/B0_live_opti_echo_omniscan3d_scan_ab_short_scan_01
```

## 证据路径

- 运行目录：`evidence/phase3/B0_live_opti_echo_omniscan3d_scan_ab_short_{image,scan}_{01,02,03}/`、`evidence/phase3/B0_live_opti_echo_omniscan3d_scan_ab_wide_{image_02,scan_01}/`（`..._wide_image_01_failed` 为碰撞作废轮）
- 原始录包（留存待清理）：短程在 `/mnt/e/B0-raw/B0_live_opti_echo_omniscan3d_scan_ab_short_*`；宽域在各运行目录 `raw/` 下（WSL 本地）
- 发布端摘要：`.../echo_scan_publisher_summary.json`、`.../omni_scan_publisher_summary.json`（B 臂）
- 云节点计数：各 run `run.log` 末行 JSON
- 代码：`configs/sensors/*.yaml`、`src/b0/adapters/sim_stonefish/{sonar_layout_config,echo_adapter,omni_adapter,echo_node,omni_node}.py`、`stage3/live_opti_acoustic_cloud.py`、`stage3/run_b0_live_opti_acoustic.py`
