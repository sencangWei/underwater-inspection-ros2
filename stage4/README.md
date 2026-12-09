# 阶段四 · 管底绕行的三维规划验证

只验证规划能否用深度绕过横跨通道的管道。使用已知仿真障碍图，不接 ROS、定位、地图接收或控制。坐标采用 NED，第三轴为深度，向下为正。

从仓库根目录执行，证据目录必须是新目录。

```bash
python3 stage4/run_pipe_underpass_demo.py --out evidence/phase4/pipe_underpass_01
```

同一次运行检查三组场景。

- **二维对照**固定起点深度，在管道前返回无路。
- **三维路线**由规划器找出下潜、管底通过和回到终点原深度的路径。
- **深度限制反例**把最大下潜深度限制在可通过范围以外，应返回无路。

查看 `pipe_underpass.png` 的侧视和三维视图。`summary.json` 记录每组结果、路径长度和净距，`route.csv` 保存三维航点，`run.log` 和 `config_snapshot` 用于核对当次运行。退出码为零表示三组结果都满足预期。该演示不证明实际声呐已获得三维净空，也不属于估计位姿驱动的闭环或 Jetson 算力验收。

## 三维体素输入

`run_pipe_volume_demo.py` 只把原管道模型作为生成测试地图和事后计算净距的依据。规划器读取已落盘的三维体素，不知道管道方程。体素明确区分已观测自由、占据、未知，只允许在满足艇体半径加余量的已观测空间内搜索。定深、管底未知、管底阻断均须无路。

```bash
python3 stage4/run_pipe_volume_demo.py --out evidence/phase4/P01_pipe_voxels_01
```

`import_octomap_leaves.py` 把阶段三原生 OctoMap 的观测叶节点转换为同一输入契约。源 `stage3_map` 为 Z 向上，XYZ 转本地 NED 的 X、−Y、−Z，不声称获得绝对经纬或海面深度基准。保留无观测体素，规划不把投影栅格或机械声呐回波沿高度拉伸。

```bash
python3 stage4/import_octomap_leaves.py \
  --leaves evidence/phase3/B0_native_octomap_snapshot_01/observed_leaves.csv \
  --frame stage3_map --resolution .1 --out evidence/phase4/B0_estimated_volume_01
```

需要查询已估计地图路径时显式传入三维 `--start` 和 `--goal`。B0 原生地图是常规场景，并没有本演示的横管，且在 0.40 m 半径加 0.15 m 余量下没有通过净空检查的三维体素。本地回放只证明 3D 地图接口和未知拒绝，不代表估计管底已可通行。
