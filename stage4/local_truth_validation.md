# 阶段四 · 无渲染真值验证

这是表 A 的控制逻辑**预检**。Stonefish 1.6 用源钟控制台程序，保留 100 Hz 物理、50 Hz 控制、同一车辆与推进器、启动支撑、接触监测和 Bar30，仅移除运行快照的相机与机械扫描声呐。真值明确用于控制对照和事后评测。脚本前推和松杆，不是操作员手柄测试。此入口不允许运行 SVIn2，不影响原速 720p 路线。

## 复跑

在已有 `stage2-sample-clock` 构建的仓库根目录下使用新的试次编号和空闲 DDS 域。

```bash
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
python3 stage4/run_b0_hold_smoke.py --physics-only --case B0 --sequence 11 --domain 210
python3 experiments/audits/audit_hold_trial.py evidence/phase4/B0_truth_hold_physics_11 \
  --trial BR2 --out evidence/phase4/B0_truth_hold_physics_11/trial_audit.json
```

`--case B1` 只用于已核对的主线清水恒流场景，流速为 NED 东向 0.30 m/s。保留出发前恒流启用回执和 XML 配置语义，静态流不使用只在动态更新时发布的流速应用话题。B1 的横向保护按已知场景单独设为 ±1.0 m，纵向、深度和 0.65 m 方向前探不变。监测碰撞仍立即退出。该几何边界不是实时测距或碰撞预测。

### 推力同源戳与离线扰动观测

旧 `ThrusterState` 的消息头用 ROS 节点当前时钟，多笔不同推力可能共用一戳。不能对这些数据假定精确动力学对应。隔离探针仅替换这条消息头来源，不改力学或控制。它标记的是刚完成的物理步对应的传感器采样戳，与该步生成的里程计一致。滚动两个里程计时间段时，刚完成的步以右端点推力为该步实际推进力。不插补缺失步。候选库通过谱系哈希校验且仅加载到 `--physics-only` 模拟器子进程。

```bash
python3 stage4/build_hold_thrust_clock.py --out .local/stage4-thrust-clock-new
build=.local/stage4-thrust-clock-new/build_provenance.json
python3 stage4/run_b0_hold_smoke.py --physics-only --case B0 --sequence 12 --domain 210 \
  --thrust-clock-build "$build"
run=evidence/phase4/B0_truth_hold_physics_12
python3 experiments/audits/audit_hold_dob_shadow.py "$run" --window hold --out "$run/dob_shadow_hold.json"
```

B1 未完成时也可审计已有任务段，使用实际 `_failed` 目录和 `--window task --seconds 4`。观察器使用速度变化、静水阻力模型、实测推进力，辨识的是水平总扰动及模型误差，不是流速。垂向浮力继续单列。离线输出不得记为 DOB 开启试次。方向限速核 `approach_speed_guard.py` 实现 v19 §6.4 的停车约束，但仍需逐方向净距覆盖、延迟和最小净减速度标定才可接控制。

## 本机实测 · 2026-12-10

| 运行 | 实测 | 判定 |
|---|---|---|
| B0 #01–03，truth | 松杆实速 0.3037 ± 0.0003 m/s，回拉前最大偏移 0.271 ± 0.003 m，保持 10 秒窗口最大偏移 6.07 ± 0.06 cm，第 10 秒偏移 3.53 ± 0.40 mm（样本标准差，n=3） | 三次完成脚本流程。未证明松杆前两秒稳在标称速度 ±3%，不计入正式 BR2。 |
| B1 #01，truth | 在横向偏移约 0.322 m 触发旧 ±0.32 m 界限，未见已监测物体的接触记录 | 已分离走廊退出和接触报警，B1 改用单独核对的走廊。 |
| B1 #02、#03，truth | 5 秒内未满足 0.05 m/s 持续 300 ms 的退出条件，两次均 `brake_timeout`。分别以约 0.242 m/s 松杆 | 已保留两次失败，未更改刹车阈值或超时。未进入保持，不算 H3。 |
| B0、B1 #03，truth | 推力同源戳修正后，任务段有效推力间隔分别为 2052/2052、956/956，未见同戳冲突。同为前 4 秒，东向原始扰动力残差中位数分别约 0.01 N、18.0 N | 说明离线可以辨别两种工况的横向载荷，绝对值仍含模型偏差。没有把补偿送进控制器。 |

运行证据见本机 `evidence/phase4/{B0,B1}_truth_hold_physics_*`。各试次保留 bag、`pilot.jsonl`、`trial_audit.json`、`run.log` 和配置快照。#03 另保存推力时钟谱系，离线观测以 `dob_shadow*.json` 留存。

后续按验证规划 §6.4、§7.5 进行人工 BR/H，须用实际松杆速度、稳速两秒、每格五次等条件筛选。H2 停点模型先用独立数据辨识再复测，不能用饱和理想模型或同包拟合冒充。B1 先解释刹车段东向残速度及实测反推，再对比 H3 的 DOB 开关。SVIn2 表 B 原速 720p 依旧等待独显。

## 追加 · 来流先于松杆的 B1/T5

B1 保留未改变目标的侧移积分后，两次完成 10 秒保持，独立真值峰值 **4.903 ± 0.019 cm**（n=2），终点 **1.088 ± 0.003 cm**。T5 用源时钟施加既有确定性双变量流，证实保留积分可以完成刹车，但回拉未收敛。均为独立的真值控制对照，不改原默认和正式验收边界。 [运行、复跑与逐次证据](../evidence/phase4/b1-t5-current-before-release-20261210/README.md)

后续 T5 #67/#68 用带物理源戳的实际推进力做显式扰动估计，未读取预设流速或流向，两次均通过原功能门限，连续保持 10.00 / 10.01 s。独立真值峰值 **6.57 ± 0.10 cm**，保持第 10 秒偏差 **4.54 ± 0.09 cm**（n=2）。仍仅为真值控制对照，不代表 SVIn2 在 T5 已经具备闭环资格。 [T5 DOB 逐次和启用方式](../evidence/phase4/t5-applied-dob-20261210/README.md)
