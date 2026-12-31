# B0 M12 历史栅格恢复试验

沿用 M10 定位库、M11 发布调度和单个串行 MapsManager。试验只在与 M11 一致的 Humble 环境中加载，限定于启用光学三维栅格、射线空闲观测、6 cm 体素、4 m 范围、5 cm 修正阈值、原始占据参数及关闭点云减法过滤的配置。当前 60 节点窗口、近场传感器及导航订阅端不变。

- 保留同一地图中正 ID 的位姿和局部栅格。预先在低优先级工作线程装配距最新观测约两个窗口之前的历史前缀。每次交给线程至多 16 个格网，线程持有独立缓存和树，矩阵只读共享。
- 仍由原生 GlobalMap 判定重建。发生修正时前台继续使用原生局部树。只在后台历史树完整时发送完整八叉树。连续修正重置等待计数，旧修正落入预装前缀时丢弃该代，重新按 ID 升序装配。两个稳定更新后补齐修正后的尾段。仅在收到新观测且历史已追平时换树。无重合的新图和显式清空丢弃旧历史。
- 点云按历史正 ID 原始栅格恢复窗口外的部分，窗口内仍走当前修正位姿和原有体素化。该处理仍在发布回调执行。临时局部树不包含全部远处历史。停机前须检查最后一条 B0_HISTORY_STATE 的历史数等于已装配数、恢复标记为 0，且最终完整树已落盘。

## 构建和验证

在独立目录用相邻 b0_map_publish 生成 M11 的 publish.cpp 并重命名为 m11.cpp，保留 schedule.h 及原有可执行文件。复制本目录的 history.h、prepare.py、cloud.py 以及 [Humble 0.23.14-1 的 GlobalMap.cpp](https://github.com/ros2-gbp/rtabmap-release/blob/release/humble/rtabmap/0.23.14-1/corelib/src/GlobalMap.cpp)。运行 python3 -B prepare.py 校验输入并生成 update.cpp 和 publish.cpp。使用与 M11 相同的 C++17 编译链接命令，把 update.cpp 加入原 publish.so，检查 ldd -r 和 LD_BIND_NOW。check_history.cpp 必须开启断言并导出符号（-rdynamic），与 M10 guarded.so 和候选 publish.so 一起运行。

M11 回放先用原生库确认错误，再对比实际候选库和修正后按正 ID 全量重建的最终二进制树。回放在输入帧之间等工作线程，验证结果一致性。实跑不等待线程。真实数据、脚本和校验信息见 E:/B0/MapHistory1231/。正式安装目录无改动，结束隔离容器后使用 M10 原入口或整套 M11 试验入口即可回退。
