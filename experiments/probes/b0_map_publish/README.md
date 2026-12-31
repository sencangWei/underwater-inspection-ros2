# B0 M11 地图发布试验

仅用于 M10 的单实例、串行地图回调。所有生成物留在试验目录，正式安装目录保持原样。

## 构建和验证

1. 在独立空目录复制本目录的四个源码与脚本文件。放入 [rtabmap_util 0.23.13-1 的 MapsManager.cpp](https://github.com/ros2-gbp/rtabmap_ros-release/blob/release/humble/rtabmap_util/0.23.13-1/src/MapsManager.cpp) 及 M10 实际运行的 `runner.py`、`nav2_replanner_node.py`、`project_octomap_slab.cpp`。输入内容由 `prepare.py` 按 SHA-256 校验。M10 的 1,797 条历史地图时刻以纳秒整数每行一条写入 `stamps.txt`。
2. 在 `rov-b0:175` 容器中只读挂载与 M10 相同的 Humble 运行库根目录到 `/ros`。进入构建目录运行 `bash build.sh`。脚本执行调度断言、回放计数、Python 编译及动态链接检查。输出 `publish.so`、`run_maps.py`、`nav_transport.py`、`binary_slab`。
3. 试验启动器将构建目录只读挂到 `/maps`。仅在 RTAB 进程的 M10 定位库之后加载 `publish.so`。同时使用生成的 runner、Nav2 订阅脚本和投影程序。二进制消息保留同一棵树的叶节点坐标、大小及占据分类，颜色和概率仍从完整树读取。三个入口需要一起切换。
4. 每次输入沿用原有缓存和增量装配。仅完整点云和完整八叉树合并待发更新，间隔按地图时间至少 3 秒。实时占据图、二维投影及定位输出不经过调度器。结束前 12 秒在本轮专用挂载目录创建 `/manual/flush_maps`，恢复逐次发送待发更新。它依赖后续回调，进程中断时不能保证落盘。结束后比对发送、订阅、录包末帧及同刻完整树与二进制树。
5. 回退时结束该试验容器，使用新的空白 `/manual` 目录和原 M10 启动器，保留 M10 定位库。不得单独回退订阅端或只移除发布库。
