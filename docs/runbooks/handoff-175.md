# 水下巡检 B0 工作站交接 · 第 175 轮

当前分支为 `feat/stage3-live-b0`。Ubuntu 24.04 x86_64 桌面保留原系统，
在 Docker 内用 Ubuntu 22.04、ROS 2 Humble、Python 3.10 跑。
主机无需安装 Humble，已有的其他 ROS 工作区也不用改。
二进制来自 i7-13650HX，编译使用过 `-march=native`，优先用支持 AVX2、FMA 的较新 x86_64 CPU。
不支持直接把该包用于 Jetson、ARM64、实机推进器或原生 ROS Jazzy。

## 移动硬盘离线迁移

把 ROV-B0-175-amd64.tar 和同名 .sha256 文件复制到新电脑空目录。预先安装 Docker Engine、zstd、xauth、Python 3 和显卡驱动，确保普通用户能运行 docker info。NVIDIA 还需按下文配置容器运行时并执行 `export B0_GPU=nvidia`。归档自带源码快照和五个附件，解包后无需登录 GitHub。导入镜像会设置本地标签 rov-b0:175。

```bash
sha256sum -c ROV-B0-175-amd64.tar.sha256
tar -xf ROV-B0-175-amd64.tar
cd underwater-inspection-ros2
bash scripts/handoff/restore175.sh all
bash scripts/handoff/restore175.sh image
bash scripts/handoff/docker175.sh --check
bash scripts/handoff/docker175.sh score reference
bash scripts/handoff/docker175.sh 176
bash scripts/handoff/docker175.sh score 176
```

离线快照没有 Git 历史。要继续提交开发，可使用下方 Git 克隆方式，在新克隆中设 B0_ASSETS 指向解包目录内 .local/handoff175 的绝对路径，复用五个附件。

## 从 GitHub 首次运行

需要可访问 [私有运行包](https://github.com/sencangWei/underwater-inspection-runtime/releases/tag/b0-175) 的 GitHub 账户。
在普通用户的图形终端操作。准备约 10 GB 可用空间。
图形会话需支持 X11 或 XWayland 和硬件加速 OpenGL 4.3 以上。
主机需有可运行 `docker info` 的 Docker Engine，安装见
[Docker Ubuntu 文档](https://docs.docker.com/engine/install/ubuntu/)。
在已有 Docker 的环境，无需另装 docker.io 或改动 Docker 数据目录。

```bash
sudo apt update
sudo apt install -y git gh zstd xauth
docker info
gh auth login
git clone --depth 1 --branch feat/stage3-live-b0 https://github.com/sencangWei/underwater-inspection-ros2.git
cd underwater-inspection-ros2
bash scripts/handoff/restore175.sh all
bash scripts/handoff/docker175.sh --check
bash scripts/handoff/docker175.sh score reference
bash scripts/handoff/docker175.sh 176
bash scripts/handoff/docker175.sh score 176
```

缺少镜像时首次检查会联网构建。也可先执行 `bash scripts/handoff/restore175.sh image` 导入预构建镜像。镜像中不保存 GitHub 凭据。预编译运行包无需拉取子模块或执行
`scripts/build.sh`。每个新仿真使用未占用的正整数轮号。不要与其他仿真并发运行。
脚本把仓库挂载为容器内的固定路径，保留绝对路径和原始 SHA 校验，写入的结果留在主机
`evidence/local-b0/`。不要在已开发的旧目录上覆盖恢复。

- Intel 或 AMD 走 /dev/dri。检查结果里的渲染器应为实际显卡。出现 llvmpipe 说明在用 CPU。
- NVIDIA 先按 [NVIDIA Container Toolkit 文档](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) 配好驱动及 Docker 运行时，在检查和启动前执行 `export B0_GPU=nvidia`。双显卡电脑注意核对输出中的渲染器。
- 缺少桌面授权时，请从已登录的图形桌面打开终端，检查 `echo "$DISPLAY"` 和 `xauth info`。脚本只传入当前显示的临时授权文件，请勿关闭整个 X 访问控制。
- 下载报 404 时先用 `gh auth status` 确认账号有私库权限。校验失败时把对应文件移出 `.local/handoff175/` 后重新运行恢复脚本。若已在其他机器下载四个附件，可设 `B0_ASSETS=/绝对路径/附件目录 bash scripts/handoff/restore175.sh all`。
- `restore175.sh runtime` 只取运行包，`records` 取原始录包和报告，`dev` 增加原生开发源文件与中间产物。all 包含以上全部。校验表在 `scripts/handoff/SHA256SUMS`。
- Ubuntu 22.04 已有 Humble 和相应系统库的机器可用 `bash scripts/handoff/run175.sh --check` 和 `bash scripts/handoff/run175.sh 176`。不同路径需 bubblewrap。Docker 方式可避免宿主机路径、依赖和 ROS 版本差异。

## 验收与续做

先运行 score reference。原始录包应有 409 条匹配推力的控制记录，其中 55 条右移，位置 RMSE 1.14 cm、P95 1.67 cm。
原始位姿按采样时间对照仿真真值，仅用于评分。打开 `.local/handoff175/velocity-results.zip` 内的 comparison.html 查看 174/175 对比。
新仿真和存档评分分开记录，机器负载和调度会改变闭环轨迹，不要求逐帧一致。
首次运行前建议最小化高 GPU 占用的后台窗口。可用 CPU 编号包含 0 至 19 时沿用原分核策略，否则由操作系统调度。
录制中只查看 pilot.jsonl、feedback.jsonl、run.log。退出后检查 summary.json、raw/metadata.yaml。
若出现 /home/awei/ros2_ws/install/local_setup.bash 缺失提示，这是归档 colcon 安装记录的旧父工作区，本次容器使用 /opt/ros/humble 和项目内安装包。以 --check 和实际运行结果判断。
若输出目录以 _failed 结尾，查看 pilot.jsonl 最后一个 run_failed 和 run.log 中第一个错误，不把中断当完成。

第 175 轮为清水无流、半速、定深接近后局部右移。双目 10 Hz、IMU 200 Hz、FLS 20 Hz，
预览 5 Hz。四角测距仅用于避障，无 Ping360、DVL 或 USBL。SVIn2 使用双目、IMU、压力及按条件启用的声呐因子。
本轮绕柱声呐因子计数为零，声呐参与局部建图与通行判断。第 175 轮初始加计零偏标准差为
0.002 m/s²，仅供静止仿真试验。实际水平速度误差未比 174 轮更低，不能当作实机标定值。

先读 stage3/native_fls/README.md。入口在 stage3/run_b0_multiview_survey.py，
局部控制在 stage3/native_fls/live_detour.py，体素证据在 stage3/probability_map.py，
短步外形检查在 stage3/dwb_shadow/incremental.py，反馈保护在 stage2/feedback_contract.py。
后续重点是停车时待确认体素的跨视角证据，以及横移中速度协方差的稳定性。
完整绕障、浑水、有流和 Jetson 部署仍待验证。保留基线与原始录包，勿直接修改归档数据。

修改 Python 后可直接运行新轮号。涉及 C++ 时，在独立克隆中保留原始工作区，先读
stage3/native_fls/build.py 和所用父版本清单。dev 包是开发快照，不保证换编译器后哈希相同。
上游 Stonefish 源码可通过 `bash scripts/handoff/submodules/prepare.sh` 初始化并应用三份补丁。
根目录 scripts/build.sh 只支持早期基础构建，不负责重现所有历史原生探针。

## 换机验证记录

源电脑为 Ubuntu 22.04.5、Intel 集显。GitHub 新克隆和私库附件恢复后，容器内 177 项回归测试通过，原始录包复算得到 960 个位置样本。容器前两次新仿真在启动期限内未获得合格反馈，日志中出现水平速度不确定和时钟超时。遇到 not_ready_before_start_deadline 先核对显卡渲染器，降低后台图形负载，再用新轮号重试，保留反馈保护和原始失败日志。新电脑上的 Ubuntu 24.04 和 NVIDIA 环境仍需实际验收。
