# B0 小滑窗 Ceres 求解器对照

**保留 Sparse Schur。** 2026-12-10 本机原速回放中，Dense Schur 对原生链路的改善不足以解决 720p 的原速位姿超时。两组同一二进制、同一输入包和配置，无真值或推进输入。仅改变线性方程组的求解器，两臂的 Ceres 实际求解器均按源时间戳核实。

| 同源戳 545 帧，各运行 1 次 | Sparse Schur 中位 / P95 | Dense Schur 中位 / P95 |
| --- | ---: | ---: |
| Ceres 线性求解 | 8.26 / 11.43 ms | 7.89 / 11.08 ms |
| 整次 Ceres 调用 | 20.29 / 26.79 ms | 18.25 / 25.22 ms |
| 原生视觉线程领任务到位姿发布 | 52.82 / 68.64 ms | 48.07 / 64.76 ms |

原生链路最慢一帧从 110.07 ms 变为 111.20 ms。输出源戳和有效性标记一致，但两组轨迹的直接差 P95 为 3.25 cm、0.328°，不是对真值精度。只有 4 个源戳的残差数完全一致，说明求解差异经后续数据关联改变了图，因此不是对冻结图测纯线性求解速度。本次为旧 B0 #18 的 480p、400 特征上限配置，不能代替 720p 独显联调。

录包 `../B0_svin2_cross_pipe_survey_18/raw/raw_0.db3` SHA-256 为 `f29bcc4e578a11a6425ef451a61c6935b606316befd0f98a1e6c21c3e983b485`。常规模型配置和协方差 QR 保留。源代码中固定 Sparse Schur 的选项只在隔离构建里增加 Dense Schur 对照，默认不变。首轮构建漏引同目录头文件，已补源目录引用，保留[失败日志](../B0_dense_schur_probe_build_01_failed/build.log)。

[构建清单](../B0_dense_schur_probe_build_02/summary.json) · [Sparse 命令](SPARSE_SCHUR/command.json) · [Dense 命令](DENSE_SCHUR/command.json) · [逐项汇总](comparison.json) · [Ceres 文档](https://ceres-solver.readthedocs.io/latest/nnls_solving.html#dense-schur-sparse-schur)
