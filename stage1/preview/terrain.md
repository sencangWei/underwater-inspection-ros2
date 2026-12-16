# 展示海床与数据复用

展示版不改 `stage1/scenes/` 的 B/T 评测配置，也不写入正式运行的 `evidence/`。地形、外观纹理、结构分别处理：地形是一张与 Bullet 碰撞面共用的 16 位高度图，管线、巡检板、桥墩及支架是模拟布置，不代表测区内实有的设施。展示开始时关闭悬浮颗粒，便于看地形，界面上仍可打开。

## 桌面默认展示的人工起伏

桌面快捷方式在实测底模的巡检区域添加一条低脊、一处凸起和一条浅沟。
最大局部抬高约 1.61 m、加深约 0.68 m。中央 12 × 6 m 区域的峰谷差
由 0.627 m 增至 2.551 m，管线和面板支座按改后的高度图重新落底。
人工起伏不等于实测地形，也不是整张图按比例夸张。每次生成的
`terrain_summary.json` 记录实际改动，`condition.yaml` 标明人工起伏。

外围另加岩肩、冲沟、岩块和角度各异的扇形、枝状珊瑚。它们是冷水珊瑚启发的合成展示物，
并非夏威夷裁块实测生物，也没有把浅海测深改称深海测绘。外围处理保留中央 18 × 18 m
区域的地形和结构，不对全幅统一抬高。 [NOAA 冷水珊瑚外形参考](https://www.fisheries.noaa.gov/national/habitat-conservation/deep-sea-coral-habitat)

中文界面的「Jerlov 水型系数」是 Stonefish 对光学表的归一化索引，不是百分比或 NTU。
太阳光、水中目标、镜头之间的两段光程都会衰减。展示默认启用两盏艇载前灯和一盏
巡检板作业灯，水体和渲染衰减模型不变。灯光是展示参数，不能用于实海照度和能见度标定。
[Stonefish 水体光学说明](https://stonefish.readthedocs.io/en/latest/environment.html)

## 原始测深展示

使用 USGS Coconut Island 案例。源文件是 2023 年 5 月 7 日多波束声呐采集的 `2023-310_CoconutIsland_0.25m_NAD83_UTM4N_G12B.xyz`。项目文件 `data/coconut_island_025m.npz` 保存来源、测深基准和投影信息以及 0.25 m 原生网格的连续小区域。没有插值、上采样或放大地形。正式发布产品由 Stalk 等于 2024 年发布，USGS 公共数据。地表形状来自测量，展示砂色材质不是由测深推断的底质。 [USGS 数据发布](https://doi.org/10.5066/P9KACPGU) · [源测深数据元数据](https://cmgds.marine.usgs.gov/catalog/spcmsc/CoconutIsland_2023_MBES_metadata.html)

| 指标 | 真实测深展示 | 原 B0 技术验证场景 |
| --- | --- | --- |
| 网格覆盖（北 × 东） | 42 × 60 m | 30 × 18 m |
| 网格间距 | 0.25 m | 0.25 m |
| 全幅峰谷差 | 3.129 m | 0.785 m |
| 中心 24 × 20 m 区域峰谷差 | 1.889 m | 未作同窗口对比 |

真实场景的范围为基准零面下 8.684–11.813 m。这个数值相对于源数据的 NAVD88/GEOID12B 零面，没有做潮位改正，不是当天海面的实际水深。水平坐标按源 NAD83(2011) / UTM 4N 的原生网格布置，模拟局部原点来自裁块中心。裁剪时保留原始测深样本，没有把坐标变换当作现场定位或测绘成果。高度转换为 16 位灰度的最大量化误差实测约 0.024 mm，仅表示编码误差，不能当作测深设备的精度。

## 生成或换成其他测区

```bash
work=$(mktemp -d)
python3 stage1/preview/render_scene.py "$work/scene" \
  --bathymetry stage1/preview/data/coconut_island_025m.npz
```

指定一个未存在的输出目录。每次输出 `world.scn`、`robot.scn`、高度图、展示纹理和 `terrain_summary.json`，后者包含坐标、深度、峰谷差、来源和驻底检查。渲染器输出中的管线与相邻被覆盖网格顶点保守留出 0.24 m 间隙，柱和支撑底端略嵌入地形。
上述命令保留测深原貌。加上 `--artificial-relief` 生成巡检区局部起伏版，
再加 `--peripheral-habitat` 生成外围地形与珊瑚。

其他公开测区可做成相同的 `.npz`，无需更改 Stonefish 源码。`depth_ned_m` 是二维深度数组，行向东增大，列向北增大，单位 m，正值向下。`spacing_m` 是方形像元大小。`provenance_json` 是 JSON 字符串，至少应提供 HTTPS `source_url`、`vertical_datum` 和 `center_lat_lon_deg`，建议同时保留来源文件、原投影、裁块边界和处理方式。尽量使用完整、有限、位于源垂直基准零面之下的连续原生裁块。普通北朝上的 GIS 栅格首行是北侧、列向东，转成此处阵列的轴序为 `array.T[:, ::-1]`，高程量还需转为正向下深度。最小覆盖 28 × 22 m 用于摆放演示结构。

没有测深文件时，省略 `--bathymetry` 可生成 60.2 × 42 m 的离线合成沙床，含浅沟、波纹与岩脊。仅借鉴实测海床的常见形态，不是某个测区的数据。 [USGS 浅沟及波纹观测](https://pubs.usgs.gov/publication/70118036) · [USGS 近海沙质与岩石露头地貌](https://pubs.usgs.gov/ds/781/OffshoreTomalesPoint/metadata/Geology_OffshoreTomalesPoint_metadata.html)
