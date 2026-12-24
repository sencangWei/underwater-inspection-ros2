# 20261224 移动障碍穿越盲设路线（真实相交）验证

状态：completed（第 3 项遗留收口第一步）
最后验证：2026-12-24

## 改动

- `stage3/run_b0_dynamic_trial.py`：新增 `crossing_keys()`，支持环境变量
  `B0_MOVING_CROSSING='x,y0,y1,t1,t2'`（world 帧；local NED x = world_x + 5.15，y 相同）
  覆盖默认 `CROSSING`；`change_trajectory` 用覆盖后的 3 个关键点写轨迹（物理结构不动）。
- `stage3/run_b0_live_opti_acoustic.py`：新增 `--moving-crossing "x,y0,y1,t1,t2"`
  （配合 `--moving-obstacle`），设置 `B0_MOVING_CROSSING` 后调用 `change_trajectory`。

## 验证（盲设 `--blind-goal 7.0 0.2` + 纯实测规划体 + `--moving-obstacle`）

### `sonar_65`：障碍横穿南侧走廊（真实拦截）

- 轨迹：`--moving-crossing=-2.95,-5.4,-3.6,40,64`（local x=2.2，NED y -5.4→-3.6，traj 40→64 s，
  即任务约 29–53 s 穿过 y=-4.56 的原盲设走廊）。
- 结果：completed、0 tracking_loss、0 recovery、到点锁存 `[7.0,-0.2]`、无接触/碰撞（`scene_contact` 0）。
- 行为：任务约 20–22 s 时 live slab 首次检出障碍（`octomap_slab_ready mask/confirmed=16`），
  重规划器在 wall 37.3 s 把路径从 12.17 m 改成 **16.9–17.3 m 的北侧绕行**；机器人掉头走北线绕行到目标。
- 注意：北侧绕行路线不在纯实测规划体覆盖率内，绕行期间 20/44 次重规划没有深度剖面
  （`depth_profile=False`，退回 2D 路径，未发布未认证剖面）；其余 24 次 `depth_profile_3d_certified=true`。

### `sonar_66`：障碍藏南侧后快速升起（贴脸压力测试）

- 轨迹：`--moving-crossing=-2.95,-7.5,-3.4,36,44`（local x=2.2，y -7.5→-3.4，traj 36→44 s）。
- 结果：completed、0 tracking_loss、0 recovery、到点 `[7.0,-0.2]`、无接触/碰撞；73/75 次重规划 certified
  （2 次拐角无剖面）；按真值算机器人-障碍最近 **XY 0.50 m**（任务 30.7 s，robot (2.45,-4.70)、障碍 (2.20,-5.13)），
  机器人偏离正常路径约 0.4–0.5 m 北侧通过。
- **重要发现**：该轮 live slab 全程 `mask=0/confirmed=0`——障碍没被检测到。原因是当时机器人深度约 1.95–2.0 m，
  前向 FLS 水平扇面在 ~2.0 m 深度，而障碍盒顶面在 ~2.15 m 深度（盒中心 2.5、半高 0.35），刚好在 FLS 扇面下方、
  又在相机垂直视场下边缘之外。属于**传感器垂直覆盖缝隙**：无碰撞是擦边通过，不是避让。

## 结论/后续

- "检测→重规划绕行→无碰撞→到点"已有 `sonar_65` 证据；但绕行路线缺实测规划体覆盖（无认证深度剖面）。
- 需要补的：FLS 垂直覆盖（扇面高度）或俯仰/多深度扫描让近场下方障碍可见；避让路线也能落在实测规划体认证区。