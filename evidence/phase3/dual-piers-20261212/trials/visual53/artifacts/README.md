# visual53 / seed24-timed-01 重建缺件

本目录补齐另一会话重建原生 SVIn2 C++ 前端所需的本地构建输入。原文件位于
`.local/visual53/` 与 `.local/seed24-timed-01/`，因 `.local/` 被 `.gitignore` 忽略，
此前未进入 Git 仓库和交接压缩包。

## 文件来源

- `evidence/phase3/dual-piers-20261212/trials/visual53/artifacts/` 对应本机 `.local/visual53/`：Frontend.cpp、include/、libokvis_frontend.a、commands.json、weak_prior.hpp、build.log、deps.d。
- `evidence/phase3/dual-piers-20261212/trials/seed24/artifacts/seed24-timed-01/` 对应本机 `.local/seed24-timed-01/`：commands.json、timed.patch、build_provenance.json、build.log、deps.d、ThreadedKFVio.cpp、libokvis_multisensor_processing.a。

未包含的大二进制 `okvis_node`、`control`、`baseline_relink` 仍在原机 `.local/` 中。

## 恢复到构建路径

```bash
v=evidence/phase3/dual-piers-20261212/trials
mkdir -p .local/visual53 .local/seed24-timed-01
cp -a "$v/visual53/artifacts/." .local/visual53/
cp -a "$v/seed24/artifacts/seed24-timed-01/." .local/seed24-timed-01/
```

校验值见各自 artifacts 目录下的 `SHA256SUMS`（与本机原文件逐字节一致）。
