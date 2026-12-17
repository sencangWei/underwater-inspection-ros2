# 第 17 次原生 SVIn2 的单变量 GP3P 对照

两份可执行文件均保留在本机 `.local/seed24-gp3p-02`。读取 [control.json](control.json) 与 [fixed.json](fixed.json) 中的 `candidate` 和 `candidate_sha256`，分别选择正常系统时间种子和固定 12345 种子。保留原有 QR 运行环境，无需设置旧版固定种子环境变量。

[一行补丁](seed.patch)只对前端两参数 GP3P 构造路径关闭 OpenGV 的随机播种。两份二进制的反汇编确认 `runRansac3d2d` 调用采样器的布尔参数分别为 1 和 0。其他 RANSAC 分支、描述子方向、线程和求解预算均保持原设置。原 QR 静态库与 Map.cpp.o 校验值见[构建证明](build_provenance.json)。两臂各自重编前端，归档成员差异仅有 Frontend.cpp.o。

本机 GCC 11.4.0 的 Ubuntu 修订号已由 .3 变为 .4。未修改前端源码的对照重编文件与同机直接重链接结果逐字节相同，和第 17 次二进制的原始 SHA 不同。在另存的比较副本中去掉 .comment 与 .note.gnu.build-id 后二进制校验值一致，前端对象也一致。用于回放的文件没有剥离任何段。本目录只记录构建及静态核验，不能据此判断轨迹是否稳定。

从项目根目录在本机新建一对试验程序，输出路径必须未被使用。

```bash
source evidence/phase3/b0-native-repeat-20261212/test-env.sh
e=evidence/phase3/dual-piers-20261212/trials/seed24
python3 "$e/build_seed.py" .local/seed24-rebuild-01
python3 "$e/pair_seed.py" .local/seed24-rebuild-01
```

新一对程序的清单位于输出目录中的 control/build_provenance.json 和 fixed.json。用 `python3 "$e/test_build.py"` 核对本目录已存档的原始试验对。
