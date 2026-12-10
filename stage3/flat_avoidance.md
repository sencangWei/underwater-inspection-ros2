# B0 固定深度在线二维避障

这条可选分支不用三维管道夹具。B0 原主柱作为障碍。艇在同一深度从柱子东侧先观察，回到上游交接点停稳。采图脚本不穿过主柱，也不走到导航终点。目标由任务开始时准入的 SVIn2 局部位姿换算。目标和交接点直接连线穿过主柱，绕向和途经点由 Nav2 计算。

1. 原生 720p 双目和原始时间戳的 SVIn2 生成 ColorOcTree。仍限制 RTAB-Map 图处理为 2 Hz，并让实际新观测参与占据装配。
2. 将交接深度两侧各 0.40 m 的三维体素投影到 0.10 m 网格。任何占据格阻挡，只有贯穿深度带的可靠自由观测才为空闲。0.40 m 来自场景物理件约 ±0.26 m 的包络、压力偏离上限 0.10 m 并向上取整。没有填补未知格。
3. 原生 Nav2 SmacPlanner2D 路径不直接驱动推进器。对同源地图、估计和 TF 逐段核对圆形 0.55 m 安全净空，再沿用现有短时授权机制。有效期、原 250 ms 估计门、1,500 ms 地图门、接触中止和单推进发布者均不变。
4. 跟踪控制独立锁定交接时的 Bar30 压力深度，不跟随路径 Z，不在 STOP 时把当前新深度当作目标。独立深度偏差超过 0.10 m 时不输出水平推力。

演示使用显式 0.60× 墙钟速度，不算原速性能。需要使用该环境已经核验的原生 SVIn2 构建、Stonefish 无桌面 EGL 核心及墙钟节拍构建。实例版本和源场景随运行快照保留。

```bash
python3 stage3/run_b0_multiview_survey.py --flat-avoidance \
  --evidence-root "$evidence_root" --sequence "$sequence" --domain "$ros_domain" \
  --pipe-camera-height 720 --pipe-bay-light-recording \
  --pipe-demo-estimator-budget --pipe-dispatch-on-pair \
  --pipe-full-qr-build "$provenance/native-build.json" \
  --pipe-offscreen-core-build "$provenance/offscreen-core-build.json" \
  --pipe-demo-paced-build "$provenance/paced-simulator-build.json" \
  --pipe-native-cpus 2,3,4,5,6,7 --pipe-aux-cpus 12,13,14,15,16,17,18,19,20,21
```

成功要求是同一场实时仿真中从现场建图到实际走完侧绕路线、达到终点且无接触。预测/原始候选路径、发出短时授权、推力变化不能分别代替闭环结论。原袋中的真值仅用于事后评测，不进入规划和控制。
