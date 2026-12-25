# B0 原速启动与估计器性能记录（2026-12-17）

## 启动：等第一帧相机后再启动 SVIn2

原速 1× 下 Stonefish 首帧相机画面约在 3.2–4.0 s（墙钟/仿真时间同速）后才发出；SVIn2 先启动时，`supported_stationary` 的 3 s 启动窗在首位有效帧前就过期，报 `outside_confirmed_startup_interval`。

修复：`scripts/handoff/wait_camera_exec.py` 等待第一帧相机图像（默认 `/bluerov2/stereo/left/image_color`）后再 `exec` 真正的估计器二进制；`stage3/wait_camera.py` 为 argv 包装。已在以下入口接入：
- `stage3/run_b0_multiview_survey.py`
- `stage3/run_b0_live_opti_acoustic.py`
- `stage3/run_b0_live_rtabmap.py`

不改变仿真速度、相机参数、传感器频率或 SVIn2 启动/安全判定。可用 `B0_DISABLE_WAIT_CAMERA=1` 关闭。

验证（原速 1×）：
- `B0_live_opti_acoustic_07`：`completed=true`，全部进程退出 0；`task_started` → `task_finished`；`initialized_from_supported_stationary frame_ns=93309334000 first_imu_ns=92269334000`；RTAB-Map `rtabmap.db` 约 11 MB，`map frames=73 nonempty=73`，回环候选 54 次拒绝 / 0 次接受。
- 手动演示链原速 `manual.sh native realtime`：`initialized_from_supported_stationary` 成功、`task_started` 正常出现。

## 性能：清理旧观测 + 协方差

实测 `[B0_SCHED_OPT]` 一帧处理时间（原速）由约 55–61 ms 降至约 37–39 ms：

1. **旧观测删除索引**：`Map` 原来用 `unordered_multimap<parameterBlockId, ResidualBlockSpec>`，删除每条观测都要顺序扫描同参数块下的全部残差（约 450 次删除/帧，累计 15–17 ms/帧）。改为两层哈希索引 `unordered_map<parameterBlockId, unordered_map<ResidualBlockId, ResidualBlockSpec>>`，删除 O(1)。补丁：`patches/okvis_fast_residual_index.patch`。
2. **边际协方差 QR**：`stage2ObservableMarginalsSquareRoot` 中 4000×75 的 `reduced_jac` 用 `Eigen::SparseQR` 约 7–10 ms；改为稠密 `HouseholderQR`（数学等价的 R 因子压缩，仍由后续 SVD 负责可观性/零空间判定），约 2 ms。补丁：`patches/okvis_dense_marginal_qr.patch`。
   - 数值核对：同一结构化矩阵上稀疏/稠密两路协方差最大相对差 4.5e-15。
3. 其余已有测点（原速）：solve 约 17 ms；marg 约 4–5 ms（原 19–27）；cov 约 10–11 ms（原 18–19）。

补丁目标路径为仓库根下 `.local/stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_ceres/...`（该目录不进 Git）。真实 visual53 文件重建出的干净候选位于 `.local/b0-real-clean/okvis_node`。

## 干净优化版完整回归（原速 1×，live opti-acoustic）

- `B0_live_opti_acoustic_07`：基线估计器（SHA `ef877ba7…`） complete，map frames `73/73`，`rtabmap.db` 11,452,416 bytes，反馈 admitted 4066，tracking_loss 1 次并恢复。
- `B0_live_opti_acoustic_10`：干净优化版（SHA `12c385eb…`，`--native-bin` 指定） complete，map frames `73/73`，`rtabmap.db` 11,485,184 bytes，反馈 admitted 4123，tracking_loss 1 次并恢复；启动 `initialized_from_supported_stationary` 正常。
- 两次均原速 1×、无调速，场景/进程配置相同，结果与基线一致。

## 默认估计器切换

实时建图入口（`run_b0_live_opti_acoustic.py`、`run_b0_live_rtabmap.py`）在存在
`.local/okvis-optimized/install/lib/okvis_ros/okvis_node`（SHA `12c385eb…`，按验收基线源码 + 两项补丁重编）时默认使用它；
设置环境变量 `B0_BASELINE_ESTIMATOR=1` 可临时回到原验收二进制。手动演示链仍使用原有 `b0-fls-front` 二进制。
