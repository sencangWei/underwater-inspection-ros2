# USGS 夏威夷 Coconut Island 实测海床

原始数据是 Stalk、Wei、Marcuson、Hatcher 与 Kranenburg 发布的 USGS 数据，DOI
10.5066/P9KACPGU。2023 年 5 月 7 日用 Norbit Winghead 多波束声呐测量，裁块使用其
0.25 m 原生 CUBE 栅格节点。发布页标注 CC0 1.0，保留 USGS 来源署名。
[USGS 发布页](https://www.usgs.gov/data/high-resolution-geophysical-and-imagery-data-collected-may-2023-near-fort-hase-marine-corps)
· [Coconut Island 测深元数据](https://cmgds.marine.usgs.gov/catalog/spcmsc/CoconutIsland_2023_MBES_metadata.html)

裁块东西 60 m、南北 42 m，共 40,729 个有效节点，无空洞填补或源网格重采样。
深度以原数据的 NAVD88/GEOID12B 零值为参照，非潮位标定的即时水深。
范围约 8.684–11.813 m，最大高差 3.129 m，无垂直夸张。网格存为每行向东、
每列向北的正深度值，仿真高度图只做 16 位编码并以网格三角面连接节点。
项目中的岩色纹理、管线、立柱、巡检板、水体及 ROV 是展示元素，不来自测量。

离线启动只用仓库附带的 `coconut_island_025m.npz`。如需复现，下载压缩包后在
本目录运行以下命令。提取器会校验原包 SHA-256 和裁块所有节点的完整性。
[原始 XYZ ZIP](https://coastal.er.usgs.gov/data-release/doi-P9KACPGU/data/CoconutIsland_2023_MBES_xyz.zip)

```bash
python3 extract_coconut_island.py /path/to/CoconutIsland_2023_MBES_xyz.zip /tmp/coconut_island_025m.npz
```
