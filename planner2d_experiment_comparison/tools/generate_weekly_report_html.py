from __future__ import annotations

import csv
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "planner2d_experiment_comparison/latest_results"
OUTPUT = ROOT / "output/html/柳思宇_20260802_路径规划项目周报.html"


def first(path: Path) -> dict[str, str]:
    return next(csv.DictReader(path.open(encoding="utf-8-sig")))


def main() -> None:
    summary_rows = list(csv.DictReader((RESULTS / "summary.csv").open(encoding="utf-8-sig")))
    summary = {row["variant"]: row for row in summary_rows}
    baseline = first(ROOT / "planner2d_astar_baseline/latest_results/results_31_queries.csv")
    b = first(ROOT / "planner2d_experiment_b_edge_cache/latest_results/results_31_queries.csv")
    c = first(ROOT / "planner2d_experiment_c_alt/latest_results/results_31_queries.csv")
    d = first(ROOT / "planner2d_experiment_d_overlay_adjacency/latest_results/results_31_queries.csv")
    d_rows = list(csv.DictReader((ROOT / "planner2d_experiment_d_overlay_adjacency/latest_results/results_31_queries.csv").open(encoding="utf-8-sig")))
    n = lambda row, key: float(row.get(key, 0) or 0)
    i = lambda row, key: int(float(row.get(key, 0) or 0))
    d_avoided = sum(i(row, "overlay_query_scan_tests_avoided") for row in d_rows)
    d_vs_b = 100 * (1 - n(summary["D_overlay_adjacency"], "mean_query_median_ms") /
                    n(summary["B_edge_cache"], "mean_query_median_ms"))

    chart_query = (RESULTS / "chart_query_median.png").resolve().as_uri()
    chart_difficult = (RESULTS / "chart_difficult.png").resolve().as_uri()
    d_query = (RESULTS / "experiment_d_query.png").resolve().as_uri()

    def footer(page: int) -> str:
        return f'<footer><span>柳思宇 · 路径规划项目周报 · 2026-08-02</span><span>第 {page} 页</span></footer>'

    table_summary = "".join(
        f'''<tr><td>{label}</td><td>{n(summary[key], "mean_query_median_ms"):.3f}</td>
<td>{n(summary[key], "p95_all_samples_ms"):.3f}</td><td>{n(summary[key], "difficult_median_ms"):.3f}</td>
<td>{n(summary[key], "speedup_vs_baseline_percent"):+.1f}%</td><td>{i(summary[key], "total_closed"):,}</td></tr>'''
        for key, label in [
            ("baseline", "Baseline"), ("B_edge_cache", "实验B"),
            ("C_ALT", "实验C"), ("D_overlay_adjacency", "实验D")]
    )

    style = r'''
*{box-sizing:border-box}html,body{margin:0;background:#dfe5ec;color:#172033;font-family:Arial,"Microsoft YaHei",sans-serif;letter-spacing:0}.page{width:210mm;height:297mm;margin:10mm auto;background:white;padding:15mm 17mm 14mm;position:relative;overflow:hidden;page-break-after:always}.page:last-child{page-break-after:auto}h1{font-size:27pt;margin:0;color:#1e406e}h2{font-size:17pt;margin:0 0 6mm;color:#1e406e;border-bottom:2px solid #3b82f6;padding-bottom:2.5mm}h3{font-size:12.5pt;margin:4.5mm 0 2mm;color:#0f766e}p,li{font-size:10.2pt;line-height:1.58;margin:1.8mm 0}ul{margin:1mm 0 2mm;padding-left:6mm}.subtitle{font-size:15pt;color:#475569;margin-top:4mm}.meta{display:grid;grid-template-columns:repeat(4,1fr);border:1px solid #cbd5e1;margin:13mm 0 7mm}.meta div{padding:3mm;border-right:1px solid #cbd5e1}.meta div:last-child{border:0}.meta b,.meta span{display:block}.meta b{font-size:8.5pt;color:#64748b;margin-bottom:1mm}.meta span{font-size:10.5pt}.lead{border-left:5px solid #f59e0b;background:#fff7e6;padding:3mm 4mm;font-size:10pt;line-height:1.55}.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:3mm;margin:3mm 0}.card{border:1px solid #d4dce6;background:#f8fafc;padding:3mm}.card b{font-size:16pt;color:#1d4ed8;display:block}.card span{font-size:8.8pt;color:#475569}.figure{width:100%;max-height:122mm;object-fit:contain;display:block;margin:3mm auto}.figure.short{max-height:76mm}.caption{text-align:center;color:#64748b;font-size:8.5pt;margin-top:1mm}.grid2{display:grid;grid-template-columns:1fr 1fr;gap:4mm}.feature{border-left:4px solid #2563eb;background:#f8fafc;padding:3mm}.feature b{display:block;margin-bottom:1mm}.feature span{font-size:9.3pt;line-height:1.45}table{width:100%;border-collapse:collapse;margin:2mm 0 4mm;font-size:8.8pt}th,td{border:1px solid #d6dde6;padding:2mm;text-align:right;vertical-align:middle}th:first-child,td:first-child{text-align:left}th{background:#365f91;color:white}tr:nth-child(even) td{background:#f6f8fb}.ok{color:#15803d;font-weight:bold}.bad{color:#b45309;font-weight:bold}.equation{text-align:center;background:#f1f5f9;border:1px solid #cbd5e1;padding:3mm;font:12pt Consolas,monospace;margin:3mm 0}.flow{display:flex;align-items:stretch;gap:2mm;margin:4mm 0}.flow div{flex:1;background:#f1f5f9;border:1px solid #cbd5e1;padding:3mm;text-align:center;font-size:9pt}.flow i{align-self:center;color:#2563eb;font-style:normal;font-weight:bold}.small{font-size:8.8pt;color:#64748b}footer{position:absolute;left:17mm;right:17mm;bottom:6mm;border-top:1px solid #cbd5e1;padding-top:2mm;display:flex;justify-content:space-between;color:#64748b;font-size:8pt}.cover{padding-top:28mm}.cover .figure{margin-top:12mm}.verdict{display:grid;grid-template-columns:repeat(2,1fr);gap:4mm;margin:4mm 0}.verdict>div{border:1px solid #d6dde6;padding:4mm}.verdict b{display:block;font-size:12pt;margin-bottom:2mm}.adopt{border-top:5px solid #0f766e}.reject{border-top:5px solid #c2410c}@media print{html,body{background:white}.page{margin:0}@page{size:A4;margin:0}}
'''

    body = f'''
<section class="page cover"><h1>路径规划项目周报</h1><p class="subtitle">静态边缓存、ALT启发式与endpoint overlay邻接优化</p>
<div class="meta"><div><b>姓名</b><span>柳思宇</span></div><div><b>日期</b><span>2026年8月2日</span></div><div><b>版本</b><span>Baseline / B / C / D</span></div><div><b>样本</b><span>31查询×30轮×4</span></div></div>
<div class="lead"><b>核心结论：</b>实验B缓存静态边碰撞状态，实验D进一步预构建endpoint overlay邻接拓扑。两者均不改变路径和A*扩展结果；D在30轮统一基准中相对baseline提升33.3%。实验C的ALT下界在当前地图上过弱，未形成有效优化。</div>
<img class="figure" src="{chart_query}"><p class="caption">图1 四版本31个逐查询中位数的均值</p>{footer(1)}</section>

<section class="page"><h2>一、本周工作与实验方法</h2><p>本周不再重复新地图绘制和SearchCell可视化，而是在稳定的普通A* baseline上针对实测热点做单变量优化。目标一是降低每个扩展节点的固定成本；目标二是测试更强启发式能否减少closed。</p>
<div class="grid2"><div class="feature"><b>Baseline</b><span>普通相邻SearchCell A*；相邻边每次在线5 cm DDA。</span></div><div class="feature"><b>实验B</b><span>静态base边状态离线缓存；动态endpoint边仍在线DDA。</span></div><div class="feature"><b>实验C</b><span>8地标ALT增强启发式；查询碰撞规则保持baseline。</span></div><div class="feature"><b>实验D</b><span>保留B，将query-local endpoint overlay邻接一次性预构建。</span></div></div>
<h3>1.1 严格控制变量</h3><table><tr><th>项目</th><th>统一口径</th></tr><tr><td>地图</td><td>540 m × 290 m；5 cm占据分辨率；同一联合边界与障碍</td></tr><tr><td>搜索图</td><td>69,849个base SearchCell；398,890条有向静态邻接记录</td></tr><tr><td>查询</td><td>困难查询 + 30组固定随机查询；种子20260714</td></tr><tr><td>正确性</td><td>普通最优A*；最终路径逐段5 cm supercover DDA复核</td></tr><tr><td>正式query_ms</td><td>包含overlay、搜索、回溯和最终复核；不含网页可视化复制</td></tr></table>
<h3>1.2 重复测量</h3><p>四个版本分别以相同O3编译参数构建并固定在同一CPU核心。每个版本先预热5轮，再对31条查询重复30轮，共3,720条正式样本。报告采用“每条查询30次中位数，再对31条取均值”，同时报告全部样本P95。</p><div class="lead">细粒度诊断复跑包含逐操作时钟，只用于说明热点归属；正式性能结论只使用无细粒度插桩的30轮样本。</div>{footer(2)}</section>

<section class="page"><h2>二、实验B：静态边碰撞缓存</h2><h3>2.1 实现</h3><p>Baseline在每次扩展节点时，对相邻SearchCell中心连线执行5 cm DDA。地图与base邻接图静态，因此同一base-to-base边在不同query中的结果不变。B在邻接构建后统一执行一次DDA，并以相同下标保存free/blocked状态。</p>
<div class="flow"><div>构建静态adjacency</div><i>→</i><div>一次性5 cm DDA</div><i>→</i><div>保存1-byte状态</div><i>→</i><div>query直接索引</div></div>
<p>涉及endpoint overlay的动态边仍在线DDA，最终路径仍独立复核，因此B不改变图、边权、启发式或搜索顺序。</p>
<table><tr><th>B指标</th><th>结果</th><th>说明</th></tr><tr><td>静态有向边</td><td>{i(b,'edge_cache_entries'):,}</td><td>与adjacency一一对应</td></tr><tr><td>free / blocked</td><td>{i(b,'edge_cache_free'):,} / {i(b,'edge_cache_blocked'):,}</td><td>blocked仅4.79%</td></tr><tr><td>31查询缓存命中</td><td>280,268次</td><td>静态边</td></tr><tr><td>31查询动态DDA</td><td>3,533次</td><td>endpoint相关边</td></tr><tr><td>离线预处理</td><td>{n(b,'edge_cache_build_ms'):.3f} ms</td><td>不计入query</td></tr><tr><td>完整缓存容量</td><td>{n(b,'memory_edge_cache_bytes')/1048576:.3f} MiB</td><td>外层1.599 + 状态0.380 MiB</td></tr></table>
<div class="cards"><div class="card"><b>{n(summary['B_edge_cache'],'mean_query_median_ms'):.3f} ms</b><span>逐查询中位数均值</span></div><div class="card"><b>+{n(summary['B_edge_cache'],'speedup_vs_baseline_percent'):.1f}%</b><span>相对baseline</span></div><div class="card"><b>{i(summary['B_edge_cache'],'total_closed'):,}</b><span>总closed，与baseline一致</span></div></div>
<p>B的困难查询中位数由{n(summary['baseline'],'difficult_median_ms'):.3f} ms降至{n(summary['B_edge_cache'],'difficult_median_ms'):.3f} ms。路径、closed、push、pop均一致，收益来自单节点碰撞检查成本下降。</p>{footer(3)}</section>

<section class="page"><h2>三、实验C：ALT地标启发式</h2><h3>3.1 设计</h3><p>欧氏启发式不反映障碍绕行。C选择8个确定性地标，预计算地标到base SearchCell的距离，并使用：</p><div class="equation">h_ALT(v,t)=max_L |d(L,v)-d(L,t)|<br>h(v,t)=max(h_Euclidean,h_ALT)</div>
<h3>3.2 结果</h3><table><tr><th>指标</th><th>结果</th><th>判断</th></tr><tr><td>预处理</td><td>{n(c,'alt_build_ms'):.3f} ms</td><td>高于B</td></tr><tr><td>距离表</td><td>{n(c,'memory_alt_bytes')/1048576:.3f} MiB</td><td>8×base节点×float</td></tr><tr><td>总closed</td><td>{i(summary['C_ALT'],'total_closed'):,}</td><td>只比baseline少8个</td></tr><tr><td>逐查询中位数均值</td><td>{n(summary['C_ALT'],'mean_query_median_ms'):.3f} ms</td><td>{n(summary['C_ALT'],'speedup_vs_baseline_percent'):.1f}%</td></tr><tr><td>困难查询</td><td>{n(summary['C_ALT'],'difficult_median_ms'):.3f} ms</td><td>慢于baseline</td></tr></table>
<h3>3.3 原因</h3><ul><li>为兼容动态overlay且保持可采纳性，地标距离使用放宽碰撞边的拓扑图，障碍信息被削弱。</li><li>25.6 m SearchCell半对角线约18.1 m；两端overlay最保守需扣除约72.4 m，许多ALT项归零。</li><li>当前地图只有4.79%的静态边blocked，图距离本身接近欧氏距离。</li><li>closed几乎不降，但每次启发式增加最多8项读取与比较。</li></ul>
<div class="lead"><b>结论：</b>不是ALT普遍无效，而是当前严格可采纳、兼容动态overlay的保守ALT在这张开阔地图上不够强。继续增加地标只会提高成本，本版本不采用。</div>{footer(4)}</section>

<section class="page"><h2>四、实验D：overlay邻接预构建</h2><h3>4.1 新热点</h3><p>B降低DDA后，邻居生成成为明显热点。原queryNeighborCells()在每次扩展时都会遍历本次query的26至56个临时SearchCell，重复调用areAdjacent()并线性去重。</p>
<h3>4.2 实现</h3><div class="flow"><div>生成起点/终点overlay</div><i>→</i><div>一次构建overlay↔base/temp拓扑</div><i>→</i><div>扩展时直接读取邻接</div></div><p>D预构建的只是拓扑关系；静态边仍用B缓存，动态overlay边仍在线5 cm DDA，保证单变量。</p>
<table><tr><th>D工作量</th><th>困难查询</th><th>31查询</th></tr><tr><td>临时overlay节点</td><td>{i(d,'overlay_temp_nodes')}</td><td>每次26至56</td></tr><tr><td>overlay邻接记录</td><td>{i(d,'overlay_adjacency_entries')}</td><td>query结束释放</td></tr><tr><td>避免重复扫描</td><td>{i(d,'overlay_query_scan_tests_avoided'):,}</td><td>{d_avoided:,}</td></tr><tr><td>一次构建时间</td><td>{n(d,'overlay_adjacency_build_ms'):.3f} ms</td><td>已计入query</td></tr><tr><td>临时邻接内存</td><td>{n(d,'memory_overlay_adjacency_bytes')/1024:.3f} KiB</td><td>困难查询估算</td></tr></table>
<img class="figure short" src="{d_query}"><p class="caption">图2 实验D困难查询，保留全部SearchCell、closed/open、parent链和路径</p>{footer(5)}</section>

<section class="page"><h2>五、统一结果与热点对应</h2><img class="figure short" src="{chart_difficult}"><p class="caption">图3 困难查询30轮中位数</p>
<table><tr><th>版本</th><th>逐查询中位数均值/ms</th><th>P95/ms</th><th>困难/ms</th><th>相对baseline</th><th>总closed</th></tr>{table_summary}</table>
<div class="cards"><div class="card"><b>33.3%</b><span>D相对baseline</span></div><div class="card"><b>{d_vs_b:.1f}%</b><span>D相对B</span></div><div class="card"><b>21.0%</b><span>D困难查询相对B</span></div></div>
<h3>5.1 困难查询诊断复跑</h3><table><tr><th>版本</th><th>邻居生成/ms</th><th>邻居过滤/ms</th><th>碰撞检查/ms</th><th>诊断总墙钟/ms</th></tr><tr><td>Baseline</td><td>{n(baseline,'profile_neighbor_generation_ms'):.3f}</td><td>{n(baseline,'profile_neighbor_filter_ms'):.3f}</td><td>{n(baseline,'profile_collision_check_ms'):.3f}</td><td>{n(baseline,'profile_total_ms'):.3f}</td></tr><tr><td>实验B</td><td>{n(b,'profile_neighbor_generation_ms'):.3f}</td><td>{n(b,'profile_neighbor_filter_ms'):.3f}</td><td>{n(b,'profile_collision_check_ms'):.3f}</td><td>{n(b,'profile_total_ms'):.3f}</td></tr><tr><td>实验D</td><td>{n(d,'profile_neighbor_generation_ms'):.3f}</td><td>{n(d,'profile_neighbor_filter_ms'):.3f}</td><td>{n(d,'profile_collision_check_ms'):.3f}</td><td>{n(d,'profile_total_ms'):.3f}</td></tr></table>
<p class="small">B主要降低碰撞检查，D进一步降低邻居生成。诊断复跑含逐操作时钟扰动，不与正式30轮数值混用。</p>{footer(6)}</section>

<section class="page"><h2>六、结论、适用条件与下一步</h2><div class="verdict"><div class="adopt"><b>推荐采用：实验D</b><p>继承B的静态边缓存，并消除endpoint overlay重复邻接判断；路径、closed、push、pop不变，性能收益稳定。</p></div><div class="reject"><b>当前不采用：实验C</b><p>ALT下界过弱，closed只减少8个，30轮结果慢5.1%；保留为严谨的负向实验。</p></div></div>
<h3>6.1 各方案适用条件</h3><table><tr><th>版本</th><th>适用情况</th><th>限制</th></tr><tr><td>Baseline</td><td>地图频繁整体变化或只规划极少次数</td><td>重复DDA与overlay扫描</td></tr><tr><td>B</td><td>静态地图、多次query</td><td>地图更新需重建/失效缓存</td></tr><tr><td>C</td><td>障碍拓扑强且能构造更紧ALT下界</td><td>当前地图不适合</td></tr><tr><td>D</td><td>当前静态高尔夫球场全局规划</td><td>保留B的缓存更新要求</td></tr></table>
<h3>6.2 下一步</h3><ul><li>以D作为后续工程baseline，补充地图更新时的边缓存局部失效机制。</li><li>评估indexed heap/decrease-key：当前31查询存在53,321次非closed pop。</li><li>针对长距离查询研究严格终止条件的双向A*，目标是减少closed。</li><li>路径压缩和曲线平滑作为输出/轨迹层单独验证，不混入本次搜索性能结论。</li></ul>
<div class="lead"><b>最终结论：</b>B和D是与当前项目结构直接对应、能被数据验证且不改变规划正确性的优化；C排除了“继续增加ALT地标”这一低收益方向。</div>
<h3>结果位置</h3><p class="small">统一对比：planner2d_experiment_comparison/latest_results/comparison.html<br>实验D查询：planner2d_experiment_d_overlay_adjacency/latest_results/query_viewer.html<br>可编辑周报：output/docx/柳思宇_20260802_路径规划项目周报.docx</p>{footer(7)}</section>
'''

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(f'<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><title>柳思宇_20260802_路径规划项目周报</title><style>{style}</style></head><body>{body}</body></html>', encoding="utf-8")
    print(OUTPUT)


if __name__ == "__main__":
    main()
