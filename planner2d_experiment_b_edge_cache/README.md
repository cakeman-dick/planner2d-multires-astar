# 实验 B：静态邻接边碰撞缓存

该目录从 `planner2d_astar_baseline` 独立复制。唯一算法变量是：静态
base SearchCell 邻接边在预处理阶段用同一套 5 cm supercover DDA 判定一次，
查询阶段 O(1) 读取结果。涉及动态起终点 overlay 的边仍在线 DDA，最终路径仍
逐段 DDA 复核。启发式保持欧氏距离，地图和固定随机查询种子均不变。

本项目从 `planner2d_handoff_20260717` 复制，只改变搜索规则：

- 保留5 cm bitset碰撞图、25.6 m根tile、深度9自适应SearchCell和endpoint overlay；
- 使用标准A*，parent只能是当前相邻SearchCell；
- 不使用Lazy Theta、parent继承、pull或搜索期层级LOS；
- 相邻边使用5 cm supercover DDA防止对角穿角；
- 最终路径继续逐段DDA复核；
- 查询页以浅蓝色显示closed节点代表样本，最多5万个；closed总数仍完整统计。

运行 `run_pointcloud_batch.ps1`，唯一输出目录为 `latest_results`。
