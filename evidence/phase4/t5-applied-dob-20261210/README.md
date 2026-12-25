# T5 变流回拉与定点 · 实测推进力扰动补偿

仅比较原 T5 变速、变向工况下的本地无渲染真值控制。环境仍按原种子、原采样率施加外流。控制算法不读取施加的来流向量，扰动估计只用已准入运动和按已完成物理步打戳的八路实测推进力。真值用于明确标注的控制对照及原包独立评分，不是 SVIn2、H3 或实机验收。

**最终 #67/#68 两次都通过原有功能门限。** 从任务 +8.93 / +8.88 秒进入保持，连续 10.00 / 10.01 秒。按独立原包计，10 秒窗口峰值 **6.57 ± 0.10 cm**，第 10 秒偏差 **4.54 ± 0.09 cm**（样本标准差，n=2）。松杆前两次的已应用水流速度均为 0.233–0.300 m/s，流向 90.0–123.9°。保持期 DOB 活跃 **500/500、501/501** 帧，无无效间隔。 [#67 原包评分](67-flow.json) · [#68 原包评分](68-flow.json) · [逐次控制及声称核对](control-audit.json)

## 证据链

- #61 保留原有松杆/回拉切换侧向积分、首次同时打开实测推进力时钟，不启用扰动补偿。仍未进入持续保持。离线原包可匹配 **2,401/2,401** 个物理步。北向等效扰动力约 **−30.5 至 +24.8 N**，不能只延续一个固定侧推积分。等效扰动力包含模型误差，不能把它当作实测海流。 [原包控制评分](61-flow.json) · [完整源戳审计](61-dob.json)
- #62 用 350 ms 滤波器，只在已准入的回拉、保持阶段用 PD＋扰动补偿替代水平 PI 里的积分项，刹车、手动、航向、深度逻辑不变。从任务 +15.29 秒开始保持了 **8.70 秒**，仍在原 24 秒截止超时，不算通过。 [逐次评分](62-flow.json)
- #63/#64 改为 150 ms 滤波，两次都在任务约 +8.88 秒进入保持，连续 **10 秒**。独立真值峰值 **6.509 / 6.515 cm**，第 10 秒 **4.490 / 4.489 cm**，每次松杆速度约 0.215 m/s。 [#63 原包评分](63-flow.json) · [#64 原包评分](64-flow.json)
- #65/#66 增加畸形推进力或超龄时立即退出候选的保护后，一次未达 10 秒、一次通过。全部 `motion_interval_invalid` 来自实际控制循环重复消费一个已准入样本后，新旧运动采样时间正好间隔 **50 ms**。不是时钟倒退，也没有放宽控制位姿时效。 [#65](65-flow.json) · [#66](66-flow.json)

最终候选把两个时间窗口分开。**40 ms** 是应用扰动补偿时的最新运动年龄。**50 ms** 是可积算的历史物理步窗口，必须五个实测推进力都在对应原始结束源戳上，缺一个也不补造。观测器使用 `dynamics_params.yaml` 中的有效质量、静水线性/二次阻力，扰动补偿向量限 **45 N**，总力仍走原控制限幅。保持原 **250 ms** 控制反馈时效、回拉方向否决、触底/碰撞保护和原来“连续 10 秒”标准。正式默认不启用。

## 复跑

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

# 原始对照不设 STAGE4_T5_APPLIED_DOB，其他参数一致。
STAGE4_T5_APPLIED_DOB=1 python3 stage4/run_b0_hold_smoke.py \
  --physics-only --case T5 --sequence 69 --domain 216 \
  --carry-crossflow-integral --carry-crossflow-return \
  --thrust-clock-build .local/stage4-thrust-clock-01/build_provenance.json
python3 experiments/audits/audit_pre_release_flow.py evidence/phase4/T5_truth_hold_physics_69 \
  --out /tmp/t5-69-independent-score.json
```

原始运行日志、机载源戳、配置快照和 bag 都保留在 `evidence/phase4/T5_truth_hold_physics_6*` 各运行目录。失败单独后缀标注，成功结果不得覆盖失败。下一步应使用以估计为唯一控制反馈的同工况复验，不把真值控制用于估计闭环补位。

本轮 `stage4/tests` 共 **243** 项通过，包含带缺束的五步积分、过期/冲突测量丢弃、方向否决和手动/刹车不启用补偿。
