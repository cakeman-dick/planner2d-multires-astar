# 实验 C：ALT 地标启发式 + 在线边 DDA

该目录从 `planner2d_astar_baseline` 独立复制。唯一查询算法变量是把欧氏
启发式增强为 8 地标 ALT 下界；相邻边在每次查询中仍使用原来的 5 cm
supercover DDA，不包含实验 B 的边状态缓存。地图、SearchCell、邻接关系、
endpoint overlay、最终路径 DDA 复核和固定查询种子均保持不变。

为兼容动态 endpoint overlay，地标距离在不删除碰撞边的静态 SearchCell
拓扑放宽图上计算，并从 ALT 差值中扣除两个 overlay 的最大映射代价。因此
启发式仍可采纳，`h=max(h_Euclidean,h_ALT)` 仍是普通最优 A*，不是 Weighted A*。

本项目从 `planner2d_handoff_20260717` 复制，只改变搜索规则：

- 保留5 cm bitset碰撞图、25.6 m根tile、深度9自适应SearchCell和endpoint overlay；
- 使用标准A*，parent只能是当前相邻SearchCell；
- 不使用Lazy Theta、parent继承、pull或搜索期层级LOS；
- 相邻边使用5 cm supercover DDA防止对角穿角；
- 最终路径继续逐段DDA复核；
- 查询页以浅蓝色显示closed节点代表样本，最多5万个；closed总数仍完整统计。

运行 `run_pointcloud_batch.ps1`，唯一输出目录为 `latest_results`。
