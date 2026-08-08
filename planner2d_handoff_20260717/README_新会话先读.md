# 新会话入口：大尺度点云地图 2D 路径规划

这是一个经过清理的项目交接包。目标是把压缩包交给任意新的 AI 对话后，使其无需访问旧会话也能准确继续工作。

## 新对话必须按顺序阅读

1. `00_新会话启动提示词.md`：用户可直接复制给新对话。
2. `01_完整上下文与对话约定.md`：任务历史、硬约束、表达要求、已确认决策和未知事项。
3. `02_代码结构与算法实现.md`：每个核心文件和运行步骤的职责。
4. `03_实验结果与性能口径.md`：最新无插桩数据、复杂度、内存和失败实验。
5. `04_下一步工作清单.md`：尚未完成的工作及优先级。

## 包内内容

- `include/planner2d/`、`src/`：当前核心 C++17 实现。
- `tools/pointcloud_batch.cpp`：困难查询加 30 个确定性随机查询的基准入口。
- `tools/make_query_viewer.py`：生成翻页式浏览器报告。
- `data/`：当前合成高尔夫球场点云与不规则边界，是完整复现实验所必需的输入。
- `run_pointcloud_batch.ps1`：Windows 单核编译、运行和报告生成脚本。
- `latest_results/`：2026-07-16 最新无热路径插桩结果与可视化。
- `大尺度点云地图2D全局路径规划_项目报告.docx`：面向汇报的 Word 文档。

## 最快运行方法

环境要求：Windows PowerShell、支持 C++17 的 `g++`、Python 3。

```powershell
powershell -ExecutionPolicy Bypass -File .\run_pointcloud_batch.ps1
```

脚本会生成 `outputs_pointcloud_batch/`。打开：

- `outputs_pointcloud_batch/query_viewer.html`：31 条查询翻页报告。
- `outputs_pointcloud_batch/index.html`：困难查询与总体摘要。
- `outputs_pointcloud_batch/results_31_queries.csv`：原始指标。

## 重要警告

- 不要在 LOS、heap push/pop、邻居遍历等高频热路径中加入阶段计时器。即使 1/4096 抽样也曾把困难查询从 `292.222 ms` 扰动到约 `848 ms`。
- 正式性能结论只能使用当前这种无热路径插桩构建。
- 当前开发机是 i7-14650HX；正式目标是 i7-13650HX，尚未在目标 CPU 验收。交接包独立复现时困难查询出现 `301.480 ms`，当前不能称为稳定通过。
- 当前点云是合成完整点云；真实点云接入、点云质量规范和 unknown 策略仍未确定。
- 论文当前不重要，不要把精力转移到论文写作，除非用户重新要求。

## 为什么没有携带旧文件

原目录包含早期几何地图验证、depth sweep、LOS cache sweep、失败插桩结果、多个历史输出和旧可执行文件。它们会干扰新会话判断，因此本包仅保留当前生产链路。历史结论已写入交接文档，而不是携带冗余文件。
