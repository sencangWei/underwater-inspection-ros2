# B0 水下建图路线规划（2026-12-17）

## 目标

真实仿真（非手动演示）的正式建图链路：长距离不漂、可回环、动态物体可清除、地图可导出并与真值离线评估。

## 推荐整体链路

```
Stonefish (双目 10 Hz 720p + IMU 200 Hz + 压力 + native FLS 20 Hz)
        │
        ▼
SVIn2 (VIO 里程计 + 协方差 + 安全契约，300 特征点实测 ~160–185 ms)
        │ admitted 位姿
        ├──────────────▶ RTAB-Map（stereo_image_proc 双目 + 同戳里程计）
        │                    ├─ 回环检测 / 位姿图优化 / 地图管理 (rtabmap.db)
        │                    └─ 内置 OctoMap 投影 (/stage3/map/octomap_full)
        │
        └──────────────▶ native FLS 3D 落图（每束按自己的采样时刻查位姿）
                            ray × range 3D 点（含高度）→ 光学云 + 声学云融合
                            (/stage3/opti_acoustic/cloud_map)
```

### 组件分工

| 需求 | 组件 | 说明 |
|---|---|---|
| 实时低延迟位姿 | SVIn2（OKVIS 改造版） | 带协方差和安全门，保留 175 轮基准的安全契约 |
| 回环、长跑不漂 | RTAB-Map | 位姿图 + 回环 + 内存管理，解决关键帧累积导致的退化 |
| 3D 占据、动态清除 | RTAB-Map 内置 OctoMap / octomap_server | 概率射线追踪 + free-space carving，导出 `.bt/.ot/.ply` |
| 声呐测高与补盲 | native FLS（128 束 × 256 bin，90° 垂直扇面，安装俯角 60°） | 已知 3D 束向，回波 `ray × range` 含高度；按每束采样时刻的插值位姿单独插入，**不进 RTAB-Map 图像同步回调** |
| 在线避障/安全规划 | 现有概率体素 / native_fls 链路 | 保留安全语义，待 RTAB-Map 验证后再评估是否切换 |

### 声呐说明

- 旧 MSIS 单波束（`/bluerov2/msis/last_beam`，`cloud_inputs.py --mapping`）：垂直扇面中心投影，不观测高度或自由空间，不能当完整 3D 点。
- 当前 native FLS（`/bluerov2/optical_acoustic_fls/image`）：128 束、90° 垂直扇面、安装俯角 60°，`_BODY_RAYS` 给出已知 3D 方向，回波含高度；但单帧是前向垂直剖面，不提供自由空间清空，且 20 Hz 与双目 10 Hz 不同步，不适合送入 RTAB-Map 同步立体回调。

## 分阶段计划

| 阶段 | 内容 | 验收 |
|---|---|---|
| P0 | 基准复位（official harness 跑 175/181 类基准并评分） | `completed=true`，评分与 1.14/1.67 cm 基准量级一致 |
| P1 | RTAB-Map 实时建图联跑（`run_b0_live_rtabmap.py` + `.local/stage3-humble/root`） | `rtabmap.db` 生成、地图更新率 ≥1 Hz、定位延迟达标 |
| P2 | 动态/Ghost 清除 + OctoMap 导出 + FLS 3D 点按采样时刻插入 | 移动物体消失；导出 `.bt/.ply`；FLS 高度有效 |
| P3 | 长跑 30 分钟 + 回环路线（`crate-revisit*`）+ 与概率体素链对照评分 | 无退化、回环触发、地图误差达标 |
| P4 | 规划/导航对接（OctoMap/概率图与 Nav2/DWA shadow 回归） | 任务完成、无异常暂停、无碰撞 |

## 延迟实测（2026-12-17，第 245/246 轮）

- 估计器优化线程持锁中位 58 ms：Ceres 求解 18.3 ms + 边缘化 22.1 ms + 协方差 16.4 ms；matching 14.1 ms；`wait_ms`≈0。
- 线程调度实验（gate 允许 2 帧在途 + keypoint 队列 1→2）：帧间隔 P90 192→142 ms，但反馈年龄中位仍 ~160 ms。瓶颈是共享 Ceres problem 下 solve/marg/cov 的串行计算，不是锁步/队列。
- 进一步优化方向：边缘化/协方差耗时优化、水平协方差模式；拆锁/快照并行风险高，需真 visual53 前端后评估。

## 构建与缺件

- `.local/visual53/Frontend.cpp`、`.local/visual53/include/`、`.local/visual53/libokvis_frontend.a`、`.local/seed24-timed-01/commands.json` 本机缺失（不在 git / dev 包中），重建目前用 `entry30-direct` 前端临时替身。
- RTAB-Map/OctoMap 运行时已补装到 `.local/stage3-humble/root`（425 包，1.7 GB）。
- `.local/` 被 `.gitignore` 忽略，构建产物/头文件不在仓库中；原机器需要将关键源文件与命令清单推到 release 或独立分支。

## 分支约定

- `feat/stage3-live-b0`：B0 巡检/基准集成分支。
- 新功能/器件/实验用独立分支：`feat/<topic>-<short>`，例如 `feat/b0-rtabmap-octomap-mapping`、`feat/b0-manual-demo-stack`。
- 每次只改一个变量，改动说明与恢复命令写入分支 README / PR；演示或交付打 tag。
