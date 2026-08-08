# 多分辨率标准A*对照项目

本项目从 `planner2d_handoff_20260717` 复制，只改变搜索规则：

- 保留5 cm bitset碰撞图、25.6 m根tile、深度9自适应SearchCell和endpoint overlay；
- 使用标准A*，parent只能是当前相邻SearchCell；
- 不使用Lazy Theta、parent继承、pull或搜索期层级LOS；
- 相邻边使用5 cm supercover DDA防止对角穿角；
- 最终路径继续逐段DDA复核；
- 查询页以浅蓝色显示closed节点代表样本，最多5万个；closed总数仍完整统计。

运行 `run_pointcloud_batch.ps1`，唯一输出目录为 `latest_results`。
