# 交接包文件清单

## 核心代码

- `include/planner2d/*.hpp`
- `src/*.cpp`
- `tools/pointcloud_batch.cpp`
- `tools/make_query_viewer.py`
- `run_pointcloud_batch.ps1`

## 完整复现输入

- `data/golf_obstacle_pointcloud.ply`：约 78.4 MB 合成 ASCII PLY 点云。
- `data/boundary_xy.csv`：不规则地图有效边界。
- `data/golf_course_map2.png` / `data/golf_course_map2.svg`：依据真实高尔夫球场结构绘制的第二版地图预览。
- `data/golf_obstacle_pointcloud2.ply`：第二版地图对应的 5 cm 连续障碍边界点云。
- `data/boundary_xy2.csv`：第二版地图边界；旧地图文件保持不变。
- `tools/generate_golf_map2.py`：第二版预览、边界与 PLY 点云的可复现生成脚本。
- `data/golf_course_real_preview2.png`：按真实卫星图比例绘制的当前预览图。
- `data/golf_obstacle_pointcloud_real2.ply`：当前二值可通行性版本的障碍点云，坐标范围约 `540 m × 290 m`。
- `data/boundary_xy_real2.csv`：当前真实区域的矩形工作边界。
- `tools/generate_real_golf_preview2.py` / `tools/generate_real_golf_pointcloud2.py`：真实比例预览和点云生成脚本。

## 最新结果

- `latest_results/results_31_queries.csv`
- `latest_results/query_viewer.html`
- `latest_results/occupancy_background.svg`
- `latest_results/query_paths.json`
- `latest_results/difficult_route_report.png`

## 交接与汇报

- `README_新会话先读.md`
- `00_新会话启动提示词.md`
- `01_完整上下文与对话约定.md`
- `02_代码结构与算法实现.md`
- `03_实验结果与性能口径.md`
- `04_下一步工作清单.md`
- `大尺度点云地图2D全局路径规划_项目报告.docx`

## 明确未包含

- 旧几何图形地图实现和旧 WaveStar/固定栅格比较输出。
- depth sweep `test/`。
- LOS cache、shortcut cap、allocation、hierarchy 等历史 sweep 工具和日志。
- 历史二进制 `.exe`。
- 插桩导致 700–1000 ms 的无效性能输出。
- 论文资料和旧论文草稿。

这些文件的有效结论已转写到上下文记录中；不携带原文件是为了避免新会话误用旧实现。
