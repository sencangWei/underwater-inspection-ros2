# 水下巡检 SLAM、建图与规划控制交接

给新电脑上的 Codex。先克隆本项目并恢复第 175 轮环境，复算存档后跑一次新的 Stonefish 闭环仿真。交付新机硬件信息、基线复算结果、新轮次日志路径和验收结果。首次验证保持算法、传感器频率和安全检查不变。

## 1. 从这份文件开始克隆

公开源码可以直接克隆。开发分支是 `feat/stage3-live-b0`，环境脚本基线提交为 `6aa978e`。默认分支和 README 里的早期演示不适用于本次验收。

```bash
git clone --branch feat/stage3-live-b0 --single-branch https://github.com/sencangWei/underwater-inspection-ros2.git
cd underwater-inspection-ros2
git status -sb
git rev-parse HEAD
```

已有工作目录先核对远端、分支和本地改动。若有冲突，另选空目录克隆，保留原工作区。后续命令在仓库根目录执行。

## 2. 恢复新电脑环境

保留 Ubuntu 24.04 x86_64 桌面，容器使用 Ubuntu 22.04、ROS 2 Humble、Python 3.10。主机无需安装 ROS。预留约 10 GB 空间。原二进制在 i7-13650HX 上使用过 `-march=native`，优先使用具备 AVX2 和 FMA 的近期 x86_64 CPU。Jetson 需要另做 ARM64 构建。

在图形桌面终端操作，检查 [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) 和显卡驱动。普通用户应能执行 docker info。需要 X11 或 XWayland、硬件 OpenGL 4.3 以上。

```bash
uname -m
lscpu
df -h .
echo "$DISPLAY"
sudo apt update
sudo apt install -y git gh zstd xauth python3
docker info
gh auth status || gh auth login
gh release view b0-175 -R sencangWei/underwater-inspection-runtime
```

[私有 Release b0-175](https://github.com/sencangWei/underwater-inspection-runtime/releases/tag/b0-175) 需要有权限的 GitHub 账号。若出现 404，核对账号和访问权限，勿把令牌写入仓库或对话。只有源码无法启动本次仿真。

```bash
bash scripts/handoff/restore175.sh all
bash scripts/handoff/restore175.sh image
```

第一条恢复运行包、开发快照、录包和报告，第二条导入预构建镜像 `rov-b0:175`。五个附件按 `scripts/handoff/SHA256SUMS` 校验。如果已有离线包，可先将 B0_ASSETS 环境变量设为解包后的 `.local/handoff175` 绝对路径，跳过 GitHub 登录和下载。无需重新编译或初始化子模块。

## 3. 先验收环境，再启动新仿真

Intel 和 AMD 默认走 /dev/dri。NVIDIA 先配置 [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)，再在当前终端执行 `export B0_GPU=nvidia`。检查输出中的 OpenGL renderer。若为 llvmpipe，先解决硬件加速问题。

```bash
bash scripts/handoff/docker175.sh --check
bash scripts/handoff/docker175.sh score reference
```

复算应与下表第 175 轮一致。随后选一个未使用的轮号，以下用 182。等运行正常退出后再评分，录制期间只看文本日志，不打开正在写入的 SQLite。

```bash
bash scripts/handoff/docker175.sh 182 && bash scripts/handoff/docker175.sh score 182
```

输出在 `evidence/local-b0/`。核对 pilot.jsonl 的 run_finished、summary.json 的 completed、raw/metadata.yaml 和评分输出。遇到 _failed 目录要保存 run_failed、feedback.jsonl 和 run.log 中的首个异常。不要并行启动多轮。

## 4. 已验证到哪里

源机 Ubuntu 22.04.5、Intel 集显。容器内 177 项回归测试通过。新机 Ubuntu 24.04 和 NVIDIA 尚待验证。

| 数据来源 | 水平 RMSE / P95 | 位置样本 | 控制记录匹配 | 其中右移匹配 |
|---|---|---:|---:|---:|
| 第 175 轮存档复算 | 1.14 / 1.67 cm | 960 | 409/409 | 55 |
| 第 181 轮容器新仿真 | 0.31 / 0.47 cm | 964 | 396/396 | 49 |

第 181 轮任务时长 97.845 秒，碰撞消息 0，暂停 13 次、恢复 13 次，累计暂停 3.84 秒。私库提供第 175 轮录包，第 181 轮数据仅作对照。第 179、180 轮曾因 not_ready_before_start_deadline 失败，出现速度不确定和时钟超时。降低后台图形负载后第 181 轮通过，尚未证明唯一根因。

评分脚本 `stage3/native_fls/score_detour.py` 按采样时刻对照仿真真值，评估在线反馈的水平误差。真值只用于评估，禁止用真值驱动控制或事后修轨冒充实时定位。半速短程预扫描结果不能代表全速、完整绕障或全局建图精度。

## 5. 当前方案与下一步

- 清水无流、半速、定深接近后局部右移。双目 10 Hz、IMU 200 Hz、FLS 20 Hz、预览 5 Hz。双目与声呐都参与建图。四角测距仅做近场避障。当前链路不启用 Ping360、DVL、USBL。
- SVIn2 使用双目、IMU、压力及满足条件的声呐因子。第 175 轮绕柱声呐因子计数为零，声呐参与了局部建图与通行判断。后续单独报告后端实际接受的因子数。初始加计零偏标准差 0.002 m/s² 仅用于静止仿真试验。
- 新机通过后先分析停车时待确认体素的跨视角证据、横移时速度协方差与暂停原因。对齐日志时间戳，查清根因后参考开源实现，每次只改变一个变量。保留原始点云和录包，避免为提高通过率放松反馈保护。
- 再验证局部绕障与恢复前进，逐步转到全速、浑水、有流和 Jetson。实机推进器不在本次交接范围内。

| 工作内容 | 文件 |
|---|---|
| 方案与启动参数 | `stage3/native_fls/README.md`、`scripts/handoff/run175.sh` |
| 仿真任务入口 | `stage3/run_b0_multiview_survey.py` |
| 局部规划控制 | `stage3/native_fls/live_detour.py` |
| 体素证据与短步检查 | `stage3/probability_map.py`、`stage3/dwb_shadow/incremental.py` |
| 反馈保护 | `stage2/feedback_contract.py` |
| 原生构建 | `stage3/native_fls/build.py`、`scripts/handoff/submodules/prepare.sh` |

Python 修改可用新轮号验证。C++ 修改先在独立克隆核对父版本和补丁，保留可运行基线。不要用早期 scripts/build.sh 覆盖恢复的原生环境。
