# 第 53 组，原生 SVIn2 弱几何支持试验

独立候选为 `.local/visual53/okvis_node`，由 [candidate.json](candidate.json) 固定哈希。基线保持 `.local/entry30-direct/okvis_node`。新候选只替换静态库的 Frontend.cpp.o，对照重链接与父二进制哈希一致。

设置 `STAGE2_VIO_WEAK_PRIOR_GATE=1` 启用。已初始化且本帧最后一次 3D–2D RANSAC 未通过原生 10 内点条件时，双目匹配结束后使用估计器当前传播位姿和原生角度误差度量，保留归一化平方误差小于 9 的历史观测，剔除其余。适配器只选取有历史观测的已初始化路标，不触碰仅在本帧新建的双目点。未对原始点云做对齐。已有严格时间门控优先，不建议同时启用。见 [前端补丁](frontend.patch)。

## 同输入短录包

第 25 轮已封存的 184 对双目图像、IMU、压力、MSIS 和时钟。核对输入库和元数据哈希，原生估计器未读取真值。评分沿用第 28 组放行前固定基准的同戳评测，放行后 121 帧。详见 [results.json](results.json)。

|版本|水平 RMSE cm|水平 P95 cm|水平速度 RMSE cm/s|
|---|---:|---:|---:|
|原版及候选关闭|0.628|1.142|0.476|
|候选开启|0.675|1.364|0.420|

候选关闭时 174 条原生状态与原版逐字节一致。开启后全段 36 帧触发筛选，共 4313 个历史观测，保留 2766，移除 1547，移除失败 0。此段位置误差略升，建议保留实验开关。首段没有覆盖第 42 轮换深异常，不能据此判定修复。运动先验错误时可能误删正确视觉约束，且未初始化路标不在本次筛选范围内。

## 复核

在仓库根目录运行以下检查。build.py 需要空闲的目标路径，已构建时无需重编。replay25.py 在新输出目录运行，历史结果不会被覆盖。

```bash
source evidence/phase3/b0-native-repeat-20261212/test-env.sh
v=evidence/phase3/dual-piers-20261212/trials/visual53
g++ -std=c++20 -Wall -Werror "$v/test_gate.cpp" -o .local/visual53/test_gate
.local/visual53/test_gate
python3 "$v/score25.py"
```
