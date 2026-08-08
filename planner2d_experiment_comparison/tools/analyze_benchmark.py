from __future__ import annotations

import csv
import html
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


VARIANTS = ["baseline", "B_edge_cache", "C_ALT", "D_overlay_adjacency"]
LABELS = {
    "baseline": "Baseline：在线边DDA",
    "B_edge_cache": "实验B：静态边缓存",
    "C_ALT": "实验C：ALT8 + 在线DDA",
    "D_overlay_adjacency": "实验D：B + overlay邻接预构建",
}
COLORS = {
    "baseline": "#64748b",
    "B_edge_cache": "#0f766e",
    "C_ALT": "#c2410c",
    "D_overlay_adjacency": "#2563eb",
}


def percentile(values: list[float], probability: float) -> float:
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = math.floor(position)
    upper = math.ceil(position)
    fraction = position - lower
    return ordered[lower] * (1 - fraction) + ordered[upper] * fraction


def load_samples(results: Path) -> dict[str, list[dict[str, str]]]:
    return {
        variant: list(csv.DictReader((results / f"{variant}_samples.csv").open(encoding="utf-8")))
        for variant in VARIANTS
    }


def grouped(rows: list[dict[str, str]]) -> dict[int, list[dict[str, str]]]:
    output: dict[int, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        output[int(row["query_index"])].append(row)
    return output


def bar_svg(items: list[tuple[str, float, str]], unit: str) -> str:
    maximum = max(value for _, value, _ in items) or 1.0
    rows = []
    for index, (label, value, color) in enumerate(items):
        y = 12 + index * 45
        width = 580 * value / maximum
        rows.append(
            f'<text x="0" y="{y + 16}" class="label">{html.escape(label)}</text>'
            f'<rect x="230" y="{y}" width="{width:.2f}" height="24" fill="{color}" rx="3"/>'
            f'<text x="{240 + width:.2f}" y="{y + 17}" class="value">{value:.3f} {unit}</text>'
        )
    height = 25 + len(items) * 45
    return (
        f'<svg viewBox="0 0 940 {height}" role="img">'
        '<style>.label{font:15px Arial,"Microsoft YaHei";fill:#172033}.value{font:bold 14px Arial;fill:#172033}</style>'
        + "".join(rows)
        + "</svg>"
    )


def main() -> None:
    results = Path(sys.argv[1] if len(sys.argv) > 1 else "latest_results")
    workspace = results.resolve().parent.parent
    samples = load_samples(results)
    by_variant = {variant: grouped(rows) for variant, rows in samples.items()}

    baseline_lengths = {
        query: float(rows[0]["path_length_m"])
        for query, rows in by_variant["baseline"].items()
    }
    correctness = []
    summaries = []
    per_query_rows = []
    baseline_query_medians: dict[int, float] = {}

    for variant in VARIANTS:
        query_medians = []
        all_times = []
        query_groups = by_variant[variant]
        all_safe = True
        lengths_equal = True
        deterministic_closed = True
        for query_index in sorted(query_groups):
            rows = query_groups[query_index]
            times = [float(row["query_ms"]) for row in rows]
            closed_values = {int(row["closed_nodes"]) for row in rows}
            safe = all(row["path_found"] == "1" and row["collision_free"] == "1" for row in rows)
            length = float(rows[0]["path_length_m"])
            same_length = abs(length - baseline_lengths[query_index]) <= 1e-3
            median = statistics.median(times)
            if variant == "baseline":
                baseline_query_medians[query_index] = median
            query_medians.append(median)
            all_times.extend(times)
            all_safe &= safe
            lengths_equal &= same_length
            deterministic_closed &= len(closed_values) == 1
            per_query_rows.append({
                "variant": variant,
                "query_index": query_index,
                "query_id": rows[0]["query_id"],
                "median_ms": median,
                "p95_ms": percentile(times, 0.95),
                "min_ms": min(times),
                "max_ms": max(times),
                "closed_nodes": int(rows[0]["closed_nodes"]),
                "path_length_m": length,
            })
        summaries.append({
            "variant": variant,
            "mean_query_median_ms": statistics.mean(query_medians),
            "median_all_samples_ms": statistics.median(all_times),
            "p95_all_samples_ms": percentile(all_times, 0.95),
            "difficult_median_ms": statistics.median(
                [float(row["query_ms"]) for row in query_groups[0]]
            ),
            "difficult_p95_ms": percentile(
                [float(row["query_ms"]) for row in query_groups[0]], 0.95
            ),
            "total_closed": sum(int(rows[0]["closed_nodes"]) for rows in query_groups.values()),
            "total_pushes": sum(int(rows[0]["open_pushes"]) for rows in query_groups.values()),
            "total_pops": sum(int(rows[0]["open_pops"]) for rows in query_groups.values()),
            "peak_memory_mb": max(float(row["peak_memory_mb"]) for row in samples[variant]),
        })
        correctness.append((variant, all_safe, lengths_equal, deterministic_closed))

    baseline_mean = summaries[0]["mean_query_median_ms"]
    for summary in summaries:
        summary["speedup_vs_baseline_percent"] = (
            100.0 * (baseline_mean - summary["mean_query_median_ms"]) / baseline_mean
        )

    with (results / "summary.csv").open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.DictWriter(output, fieldnames=list(summaries[0]))
        writer.writeheader()
        writer.writerows(summaries)
    with (results / "per_query.csv").open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.DictWriter(output, fieldnames=list(per_query_rows[0]))
        writer.writeheader()
        writer.writerows(per_query_rows)

    summary_by_variant = {row["variant"]: row for row in summaries}
    mean_chart = bar_svg([
        (LABELS[v], summary_by_variant[v]["mean_query_median_ms"], COLORS[v])
        for v in VARIANTS
    ], "ms")
    difficult_chart = bar_svg([
        (LABELS[v], summary_by_variant[v]["difficult_median_ms"], COLORS[v])
        for v in VARIANTS
    ], "ms")

    table_rows = "".join(
        "<tr>"
        f"<td>{html.escape(LABELS[row['variant']])}</td>"
        f"<td>{row['mean_query_median_ms']:.3f}</td>"
        f"<td>{row['median_all_samples_ms']:.3f}</td>"
        f"<td>{row['p95_all_samples_ms']:.3f}</td>"
        f"<td>{row['difficult_median_ms']:.3f}</td>"
        f"<td>{row['speedup_vs_baseline_percent']:+.1f}%</td>"
        f"<td>{row['total_closed']:,}</td>"
        "</tr>"
        for row in summaries
    )
    correctness_rows = "".join(
        f"<tr><td>{html.escape(LABELS[v])}</td><td>{'31/31' if safe else 'FAIL'}</td>"
        f"<td>{'一致' if lengths else '不一致'}</td>"
        f"<td>{'稳定' if closed else '变化'}</td></tr>"
        for v, safe, lengths, closed in correctness
    )
    features = [
        ("Baseline", "普通相邻SearchCell A*；每次扩展对相邻边在线5 cm DDA。"),
        ("实验B", "静态base边碰撞状态离线缓存；动态endpoint边仍在线DDA。"),
        ("实验C", "8地标ALT增强启发式；碰撞仍在线DDA，但保守下界在当前地图上较弱。"),
        ("实验D", "保留B，同时把query-local endpoint overlay邻接拓扑一次性预构建。"),
    ]
    feature_html = "".join(
        f'<div class="feature"><b>{title}</b><span>{text}</span></div>'
        for title, text in features
    )

    static_paths = {
        "baseline": workspace / "planner2d_astar_baseline/latest_results/results_31_queries.csv",
        "B_edge_cache": workspace / "planner2d_experiment_b_edge_cache/latest_results/results_31_queries.csv",
        "C_ALT": workspace / "planner2d_experiment_c_alt/latest_results/results_31_queries.csv",
        "D_overlay_adjacency": workspace / "planner2d_experiment_d_overlay_adjacency/latest_results/results_31_queries.csv",
    }
    static_rows = {
        variant: next(csv.DictReader(path.open(encoding="utf-8-sig")))
        for variant, path in static_paths.items()
    }
    number = lambda row, key: float(row.get(key, 0) or 0)
    preprocessing_rows = [
        ("Baseline", 0.0, 0.0, "无新增离线结构"),
        (
            "实验B",
            number(static_rows["B_edge_cache"], "edge_cache_build_ms"),
            number(static_rows["B_edge_cache"], "memory_edge_cache_bytes") / 1048576,
            "静态边状态；包含外层vector对象",
        ),
        (
            "实验C",
            number(static_rows["C_ALT"], "alt_build_ms"),
            number(static_rows["C_ALT"], "memory_alt_bytes") / 1048576,
            "8×base SearchCell的float距离表",
        ),
        (
            "实验D",
            number(static_rows["D_overlay_adjacency"], "edge_cache_build_ms"),
            (
                number(static_rows["D_overlay_adjacency"], "memory_edge_cache_bytes")
                + number(static_rows["D_overlay_adjacency"], "memory_overlay_adjacency_bytes")
            ) / 1048576,
            f"B缓存 + 困难查询在线overlay构建 {number(static_rows['D_overlay_adjacency'], 'overlay_adjacency_build_ms'):.3f} ms",
        ),
    ]
    preprocessing_html = "".join(
        f"<tr><td>{name}</td><td>{milliseconds:.3f}</td><td>{memory:.3f}</td><td>{detail}</td></tr>"
        for name, milliseconds, memory, detail in preprocessing_rows
    )
    diagnostic_rows = [
        (
            "Baseline",
            number(static_rows["baseline"], "profile_neighbor_generation_ms"),
            number(static_rows["baseline"], "profile_neighbor_filter_ms"),
            number(static_rows["baseline"], "profile_collision_check_ms"),
            number(static_rows["baseline"], "profile_total_ms"),
        ),
        (
            "实验B",
            number(static_rows["B_edge_cache"], "profile_neighbor_generation_ms"),
            number(static_rows["B_edge_cache"], "profile_neighbor_filter_ms"),
            number(static_rows["B_edge_cache"], "profile_collision_check_ms"),
            number(static_rows["B_edge_cache"], "profile_total_ms"),
        ),
        (
            "实验D",
            number(static_rows["D_overlay_adjacency"], "profile_neighbor_generation_ms"),
            number(static_rows["D_overlay_adjacency"], "profile_neighbor_filter_ms"),
            number(static_rows["D_overlay_adjacency"], "profile_collision_check_ms"),
            number(static_rows["D_overlay_adjacency"], "profile_total_ms"),
        ),
    ]
    diagnostic_html = "".join(
        f"<tr><td>{name}</td><td>{generation:.3f}</td><td>{filtering:.3f}</td><td>{collision:.3f}</td><td>{total:.3f}</td></tr>"
        for name, generation, filtering, collision, total in diagnostic_rows
    )
    avoided = number(static_rows["D_overlay_adjacency"], "overlay_query_scan_tests_avoided")

    page = f'''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>路径规划实验对比</title>
<style>body{{margin:0;background:#eef2f6;color:#172033;font-family:Arial,"Microsoft YaHei",sans-serif}}main{{max-width:1200px;margin:auto;padding:24px}}section{{background:#fff;border:1px solid #d6dde6;border-radius:8px;padding:18px;margin:14px 0}}h1{{font-size:28px}}h2{{font-size:20px}}table{{width:100%;border-collapse:collapse}}th,td{{padding:9px;border-bottom:1px solid #e5e7eb;text-align:right}}th:first-child,td:first-child{{text-align:left}}th{{background:#edf2f7}}.features{{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}}.feature{{border-left:5px solid #2563eb;background:#f8fafc;padding:12px}}.feature b,.feature span{{display:block}}.feature span{{margin-top:6px;line-height:1.5}}.note{{border-left:4px solid #f59e0b;background:#fffbeb;padding:10px;line-height:1.6}}a{{color:#1d4ed8}}@media(max-width:800px){{.features{{grid-template-columns:1fr}}}}</style></head><body><main>
<h1>Baseline / B / C / D 路径规划实验对比</h1>
<p>同一地图、同一31组查询、固定随机种子20260714；每个版本预热5轮，正式重复30轮并固定到同一CPU核心。</p>
<section><h2>四种方案的区别</h2><div class="features">{feature_html}</div></section>
<section><h2>31个查询的逐查询中位数均值</h2>{mean_chart}</section>
<section><h2>左下到右上困难查询中位数</h2>{difficult_chart}</section>
<section><h2>完整统计</h2><table><tr><th>版本</th><th>逐查询中位数均值/ms</th><th>全部样本P50/ms</th><th>全部样本P95/ms</th><th>困难查询/ms</th><th>相对baseline</th><th>总closed</th></tr>{table_rows}</table></section>
<section><h2>正确性检查</h2><table><tr><th>版本</th><th>碰撞安全</th><th>路径长度相对baseline</th><th>重复轮次closed</th></tr>{correctness_rows}</table></section>
<section><h2>预处理与额外内存</h2><table><tr><th>版本</th><th>离线预处理/ms</th><th>核心新增结构/MiB</th><th>口径</th></tr>{preprocessing_html}</table><div class="note">实验D的overlay邻接是每次query内的临时结构，不计入离线预处理；困难查询约5.8 KiB，并避免约{avoided:,.0f}次重复临时节点扫描。</div></section>
<section><h2>困难查询诊断复跑</h2><table><tr><th>版本</th><th>邻居生成/ms</th><th>邻居过滤/ms</th><th>碰撞检查/ms</th><th>诊断总墙钟/ms</th></tr>{diagnostic_html}</table><div class="note">诊断复跑包含逐操作高精度时钟，只用于定位热点，不与上方正式30轮中位数混用。B主要降低碰撞检查；D进一步降低邻居生成。</div></section>
<section><h2>如何理解</h2><div class="note">B和D优化的是每个扩展节点的工作量，因此closed可以完全不变但时间下降。C试图减少closed，但当前ALT下界几乎被欧氏距离支配。短查询只有亚毫秒至数毫秒，最终结论以30轮中位数和配对差值为准，而不是单次最快值。</div></section>
<section><h2>详细结果与查询可视化</h2><p><a href="summary.csv">汇总CSV</a> · <a href="per_query.csv">逐查询统计CSV</a></p><p><a href="../../planner2d_astar_baseline/latest_results/query_viewer.html">Baseline查询页</a> · <a href="../../planner2d_experiment_b_edge_cache/latest_results/query_viewer.html">实验B查询页</a> · <a href="../../planner2d_experiment_c_alt/latest_results/query_viewer.html">实验C查询页</a> · <a href="../../planner2d_experiment_d_overlay_adjacency/latest_results/query_viewer.html">实验D查询页</a></p></section>
</main></body></html>'''
    (results / "comparison.html").write_text(page, encoding="utf-8")
    (results / "summary.json").write_text(
        json.dumps({"summaries": summaries, "correctness": correctness}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(results / "comparison.html")


if __name__ == "__main__":
    main()
