# T2 原生 720p 同包复核 · 2026-12-10

**末段声学约束丢失的一项根因已复现并修正到离线作业配置。** 现有 720p 评分用了冻结的 0.35 m/s 搜索上限，同航迹早期夹具已证明末段可超过它。把夹具离线评分显式设到已有的 0.48 m/s，#01/#04 两包都恢复末段可用约束。没改生产值，没解决中途空档或稳定在线定位。

## 原始输入与证据

使用 [4090D 原生 720p #01/#04](../../phase4/4090d_latency_t2_720p_20261210/README.md) 的同两个原速录包，本地只复制评分用的原始序列化消息。原包与采集不重跑。每个只读子包保留原消息 ID、接收时间和 CDR 字节共约 9 MB，含原 /clock、IMU、水压、逐束声呐以及只用于后验评分的夹具位姿。两次源端与子包逐话题哈希相同，场景、声呐外参、采集记录均使用当次快照。0.35 m/s 复现了旧版的全部接纳锚点及决策时间，惯性评分差不超过 2.3e−15 m。[子包 #01](cloud-01/subset-manifest.json) · [子包 #04](cloud-04/subset-manifest.json) · [抽取脚本](extract-cloud-subset.py) · [参数更改](changes.md)

在 +29 s 后，两个包的每个完整扫腿都能核对到两根柱的实际回波。冻结设置下，#01 的 6 个、#04 的 5 个晚段候选全部是“未找到速度在限制内的收敛解”，不是没扫到结构。修正后 5 条新增晚段约束中，4 条配准速度范数为 0.378–0.438 m/s，超过旧搜索界。另一条得到 0.349 m/s，虽在旧界以内，放宽候选搜索空间后才收敛到这一解。+29 s 以前的接纳锚点和到达时间相同。

## 同包对照

| 原包 | 改动 | 任务内接纳 / +29 s 后 | 最长决策间隔 | 任务末无新鲜声学支持 | 全段水平 RMS / 终点误差 |
|---|---|---:|---:|---:|---:|
| #01 | 0.35 → 0.48 m/s，每臂 1 次 | 7 → 10 / 0 → 3 | 12.50 → 12.50 s | 7.25 → 0.00 s | 0.520 → 0.520 m / 0.364 → 0.339 m |
| #04 | 0.35 → 0.48 m/s，每臂 1 次 | 8 → 10 / 0 → 2 | 9.75 → 7.50 s | 7.14 → 0.00 s | 0.677 → 0.665 m / 1.665 → 1.508 m |

[配准 #01 A](cloud-01-035/summary.json) · [配准 #01 B](cloud-01-048/summary.json) · [惯性评分 #01 A](cloud-01-035-inertial/summary.json) · [惯性评分 #01 B](cloud-01-048-inertial/summary.json)
[配准 #04 A](cloud-04-035/summary.json) · [配准 #04 B](cloud-04-048/summary.json) · [惯性评分 #04 A](cloud-04-035-inertial/summary.json) · [惯性评分 #04 B](cloud-04-048-inertial/summary.json)

本地另对早期的短量程原角与扩角两个独立夹具包做了同样 A/B，晚段接纳分别 0 → 2、0 → 3，复现该差异，不与 720p 数据混算。[原角旧包](short-budget-048/summary.json) · [扩角旧包](late-side-048/summary.json)

## 开源短窗思路的同包对照

Constructor University 的 Ping360 方案把逐束回波按运动先验拼成可重叠的子扫描，原公开实现有 DVL 输入，不直接移植。我们复用已有不复用声束的短扫段候选，只使用原 IMU 和原逐束数据作隔离测试。#01 决策间隔 12.50 → 9.09 s，#04 为 7.50 → 7.60 s，但两个包的全段水平 RMS **0.520 → 0.586 m、0.665 → 0.823 m**，暂不启用。试验说明间隔变短不是充分条件。应继续针对中段弱约束方向，先核对与几何一致且不过度重复的约束，再验证位移重建，如仍缺支撑再重新获取互补观测角度。[开源 Ping360 与 DVL](https://github.com/constructor-robotics/underwaterSLAM_2D_lowCost) · [声学退化与方向选择](https://www.cs.cmu.edu/~kaess/pub/Westman20joe.pdf) · [Ping360 原生转扫协议](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/) · [短扫复测 #01](cloud-01-048-rolling/summary.json) · [短扫复测 #04](cloud-04-048-rolling/summary.json)

## 中段仅补入可证明的 XY 约束

双向雅可比审计显示，#01 在 +17.69 / +19.09 s 主要退化的是允许航向一同变化时的位姿配准。+20.49 s 则是时间加权速度的两个方向比 0.213 / 0.196 均低于 0.22，弱轴为机体前向向右约 24°。#04 与前两个事件同类。保持门限不变，再用已存在的 IMU 转角误差界做一次隔离复测。它只读取现有 3.6 s 静止夹具中的 3 s 标定前缀，并对结果做相干航向扰动复算，不输出声呐航向或高度。

两个包都补回一条 +17.69/+17.89 s 的可信 XY 约束，独立后验误差 **3.9/4.6 mm**，其他通过的约束时间不变。最长间隔 **12.50→7.70 s、7.50→6.50 s**。但是经现有速度修正器，全段 RMS **0.520→0.489 m、0.665→0.721 m**，最终偏移两包都变大，保留作诊断，不切默认。下一步需排查融合如何把一条准确的迟到相对位移作用到当前速度，不能按“两柱都有回波”或“量测越多越好”放行。此复测不能外推到海中移动启动。[双向审计 #01](cloud-01-048-modes/staged-registrations.jsonl) · [双向审计 #04](cloud-04-048-modes/staged-registrations.jsonl) · [有界 IMU 参数复跑脚本](replay-bounded-yaw.py) · [融合 #01](cloud-01-048-bounded-yaw-inertial/summary.json) · [融合 #04](cloud-04-048-bounded-yaw-inertial/summary.json)

补充对照已用现有的有界迟到地图分支复跑，不改变已发布历史。11 条约束的两包 RMS 均改善，但当前位置瞬时修正达 0.67–0.78 m，不能作为连续控制反馈。[同包迟到量测对照](delayed-replay.md)

## 复跑与边界

在仓库根目录运行，替换 `cap`、`a`、`b` 为未使用的输出编号或路径。原包只用于评估链，不启动生产定位或控制。

```bash
source /opt/ros/humble/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cap=evidence/phase3/t2-fixture-speed-profile-20261210/cloud-01
a=/tmp/t2-native-720p-speed-a
b=/tmp/t2-native-720p-speed-b
python3 tools/score/score_t2_sector_capture.py "$cap" "$a" \
  --causal-warm-start --oscillation-retry --task-only-support
python3 tools/score/score_t2_sector_capture.py "$cap" "$b" \
  --causal-warm-start --oscillation-retry --task-only-support --fixture-speed-envelope
python3 stage3/replay_t2_fixture_inertial.py "$cap" "$a" "$a-inertial" \
  --evaluate-truth --white-gyro-fixture
python3 stage3/replay_t2_fixture_inertial.py "$cap" "$b" "$b-inertial" \
  --evaluate-truth --white-gyro-fixture
```

第一次子包评分缺少用来读原声呐外参的 `robot.scn`，四个同时启动的评估都在同一前置处报错。未产出评分；补齐原文件并与原快照逐字节核验后复跑成功。[失败记录](setup_01_failed/)

本轮只验证源时钟上的可用性和夹具离线水平误差，不是实时 DDS 延迟、移动初始化、六轴精度、自由艇抗流或接管验证。冻结生产配置、5 s 去畸变窗口、1.15 m 平移界、双向秩和留出门、原帧率与扇区均未修改。
