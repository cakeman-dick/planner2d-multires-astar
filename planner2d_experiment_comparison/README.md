# 路径规划实验统一基准

运行 `run_benchmark.ps1` 会分别编译 baseline、实验 B、实验 C 和实验 D，
固定到同一 CPU 核心，每个版本预热 5 轮后对相同 31 组查询重复 30 轮。
输出位于 `latest_results/`，其中 `comparison.html` 提供直观对比，
`summary.csv` 和 `per_query.csv` 保留可复核数据。
