from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path


def number(row: dict[str, str], key: str) -> float:
    return float(row.get(key, 0) or 0)


def main() -> None:
    output = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs_pointcloud_batch")
    rows = list(csv.DictReader((output / "results_31_queries.csv").open(encoding="utf-8")))
    path_items = {item["id"]: item for item in json.loads((output / "query_paths.json").read_text(encoding="utf-8"))}
    order = [rows[0]] + sorted(rows[1:], key=lambda row: number(row, "query_ms"), reverse=True)
    total_peak = max(number(row, "peak_memory_mb") for row in rows)

    svg = (output / "difficult_lower_left_to_upper_right.svg").read_text(encoding="utf-8")
    svg = re.sub(r"<polyline\b[^>]*/>\s*", "", svg)
    svg = re.sub(r"<circle\b[^>]*/>\s*", "", svg)
    svg = re.sub(r'<g fill="none" stroke="#a78bfa".*?</g>\s*', "", svg, flags=re.S)
    (output / "occupancy_background.svg").write_text(svg, encoding="utf-8")

    queries = []
    for position, row in enumerate(order):
        query_id = row["scenario"].split("_1000000m2_")[-1]
        queries.append({
            "id": query_id,
            "label": "左下到右上困难查询" if position == 0 else query_id,
            "start": [number(row, "start_x"), number(row, "start_y")],
            "goal": [number(row, "goal_x"), number(row, "goal_y")],
            "pathPoints": path_items.get(query_id, {}).get("path", []),
            "narrowPoints": path_items.get(query_id, {}).get("narrow", []),
            "m": {key: number(row, column) for key, column in {
                "query": "query_ms", "propagate": "propagate_ms", "extract": "path_extract_ms",
                "peak": "peak_memory_mb", "closed": "closed_nodes", "pushes": "open_pushes",
                "pops": "open_pops", "queue": "max_queue_size", "los": "los_calls",
                "blocked": "los_blocked", "hierarchy": "los_hierarchy_nodes_visited",
                "finalDda": "los_cells_visited", "path": "path_length_m", "waypoints": "path_waypoints",
                "overlayMs": "endpoint_overlay_ms", "heapPushMs": "heap_push_ms",
                "heapPopMs": "heap_pop_ms", "neighborGenerationMs": "neighbor_generation_ms",
                "neighborLoopMs": "neighbor_loop_ms", "searchLosMs": "search_los_ms",
                "lazyPullMs": "lazy_pull_ms", "backtrackMs": "path_backtrack_ms",
                "validationMs": "final_validation_ms", "resultCopyMs": "result_copy_ms",
            }.items()},
            "found": row["path_found"] == "1",
            "free": row["collision_free"] == "1",
        })

    template = r'''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>点云地图查询报告</title>
<style>body{margin:0;background:#eef2f7;color:#172033;font-family:Arial,"Microsoft YaHei",sans-serif}main{max-width:1500px;margin:auto;padding:18px}.toolbar{display:flex;gap:8px;align-items:center;flex-wrap:wrap;background:white;padding:12px;border:1px solid #d4dbe5;border-radius:8px}button,select{font-size:16px;padding:7px 12px}select{min-width:360px}.layout{display:grid;grid-template-columns:minmax(500px,1fr) minmax(520px,1fr);gap:14px;margin-top:14px}.panel{background:white;border:1px solid #d4dbe5;border-radius:8px;padding:14px}.map{position:relative;background:#fff;border:1px solid #cbd5e1;aspect-ratio:1212.749/1021.824;overflow:hidden}.map img,.map canvas{position:absolute;width:100%;height:100%;left:0;top:0}.map canvas{z-index:2}.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.card{background:#f8fafc;padding:9px;border-radius:5px}.card b{display:block;font-size:18px;margin-top:4px}.ok{color:#15803d}.bad{color:#b91c1c}table{width:100%;border-collapse:collapse;font-size:13px;margin-bottom:12px}th,td{padding:6px 8px;border-bottom:1px solid #e5e7eb;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#edf2f7}.note{background:#f8fafc;border-left:4px solid #64748b;padding:8px;line-height:1.55;margin:8px 0}@media(max-width:1000px){.layout{grid-template-columns:1fr}.cards{grid-template-columns:repeat(2,1fr)}}</style></head><body><main>
<h1>完整点云地图查询翻页报告</h1><div class="toolbar"><button id="prev">上一页</button><button id="next">下一页</button><select id="querySelect"></select><span id="page"></span></div><div class="layout"><section class="panel"><h2 id="title"></h2><div class="map"><img src="occupancy_background.svg"><canvas id="canvas"></canvas></div><p>紫色：路径；绿色：起点；红色：终点；灰色：膨胀碰撞占据。最终路径用 0.05 m supercover DDA 复核。</p></section><section class="panel"><div id="summary"></div><h3>具体操作与复杂度</h3><div id="operations"></div><h3>内存分解</h3><div id="memory"></div></section></div>
<script>const queries=__DATA__,totalPeak=__PEAK__;let index=0;const select=document.getElementById('querySelect'),canvas=document.getElementById('canvas'),ctx=canvas.getContext('2d');const f=x=>Number(x).toLocaleString('zh-CN',{maximumFractionDigits:3});
function timingRows(m){return [['endpoint overlay',m.overlayMs,'精确，独占'],['heap push',m.heapPushMs,'1/4096 抽样估算；'+f(m.pushes)+' 次'],['heap pop',m.heapPopMs,'1/4096 抽样估算；'+f(m.pops)+' 次'],['neighbor generation',m.neighborGenerationMs,'1/4096 抽样估算；主扩展与 pull'],['neighbor loop',m.neighborLoopMs,'1/4096 抽样估算，包含 heap push'],['search LOS',m.searchLosMs,'1/4096 抽样估算；不含超长拒绝'],['Lazy pull',m.lazyPullMs,'1/4096 抽样估算；含邻居与 LOS'],['path backtrack',m.backtrackMs,'精确，独占'],['final validation',m.validationMs,'精确，独占；supercover DDA'],['result search-cell copy',m.resultCopyMs,'精确，独占；仅报告需要']].map(r=>'<tr><td>'+r[0]+'</td><td>'+f(r[1])+'</td><td>'+r[2]+'</td></tr>').join('')}
function draw(q){const h=1021.824;canvas.width=1213;canvas.height=1022;ctx.clearRect(0,0,canvas.width,canvas.height);ctx.save();ctx.translate(0,h);ctx.scale(1,-1);ctx.strokeStyle='#7c3aed';ctx.lineWidth=0.2;ctx.beginPath();q.pathPoints.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));ctx.stroke();ctx.fillStyle='rgba(249,115,22,.70)';q.narrowPoints.forEach(p=>{ctx.beginPath();ctx.arc(p[0],p[1],1.2,0,Math.PI*2);ctx.fill()});for(const [p,c] of [[q.start,'#16a34a'],[q.goal,'#dc2626']]){ctx.fillStyle=c;ctx.beginPath();ctx.arc(p[0],p[1],7,0,Math.PI*2);ctx.fill()}ctx.restore();const m=q.m,logQ=Math.log2(Math.max(1,m.queue)),heap=(m.pushes+m.pops)*logQ;document.getElementById('title').textContent='第 '+(index+1)+' 页：'+q.label;document.getElementById('page').textContent=(index+1)+' / '+queries.length;document.getElementById('summary').innerHTML='<div class="cards"><div class="card">在线总时间<b>'+f(m.query)+' ms</b></div><div class="card">进程峰值<b>'+f(totalPeak)+' MiB</b></div><div class="card">状态<b class="'+(q.found&&q.free?'ok':'bad')+'">'+(q.found&&q.free?'path OK':'CHECK')+'</b></div><div class="card">传播搜索<b>'+f(m.propagate)+' ms</b></div><div class="card">提取/验证/复制<b>'+f(m.extract)+' ms</b></div><div class="card">路径<b>'+f(m.path)+' m / '+f(m.waypoints)+' 点</b></div></div><p>start=('+f(q.start[0])+', '+f(q.start[1])+')，goal=('+f(q.goal[0])+', '+f(q.goal[1])+')</p>';document.getElementById('operations').innerHTML='<table><tr><th>指标</th><th>数值</th><th>计算/含义</th></tr><tr><td>closed nodes N</td><td>'+f(m.closed)+'</td><td>实际扩展节点</td></tr><tr><td>open pushes / pops</td><td>'+f(m.pushes)+' / '+f(m.pops)+'</td><td>二叉堆入队/出队</td></tr><tr><td>max queue Q</td><td>'+f(m.queue)+'</td><td>log₂Q='+f(logQ)+'</td></tr><tr><td>heap 参考工作量</td><td>'+f(heap)+'</td><td>(pushes+pops)×log₂Q</td></tr><tr><td>LOS calls / blocked</td><td>'+f(m.los)+' / '+f(m.blocked)+'</td><td>Lazy 验证与 pull</td></tr><tr><td>hierarchy nodes</td><td>'+f(m.hierarchy)+'</td><td>层级摘要实际访问量；均值 '+f(m.hierarchy/Math.max(1,m.los))+'/LOS</td></tr><tr><td>final supercover DDA</td><td>'+f(m.finalDda)+'</td><td>最终路径逐 cell 复核</td></tr></table><h4>分阶段计时（插桩实测）</h4><table><tr><th>阶段</th><th>时间 / ms</th><th>口径</th></tr>'+timingRows(m)+'</table><div class="note"><b>复杂度：</b>堆参考工作量 O((pushes+pops)×log₂Q)；层级 LOS 以实际 hierarchy nodes 计；最终 DDA 为 O(ΣK_final)。</div><div class="note"><b>计时口径：</b>包含式阶段彼此重叠，不能把所有行相加。总在线时间以 query_ms 为准；细粒度时钟调用会产生插桩扰动。</div>';document.getElementById('memory').innerHTML='<table><tr><th>结构</th><th>MiB</th><th>用途</th></tr><tr><td>碰撞 bitset + 层级摘要</td><td>78.792</td><td>必须</td></tr><tr><td>SearchCell capacity</td><td>72.000</td><td>必须</td></tr><tr><td>邻接外层 + ID</td><td>43.627</td><td>当前实现</td></tr><tr><td>bins</td><td>4.504</td><td>邻居定位</td></tr><tr><td>总进程峰值</td><td>'+f(totalPeak)+'</td><td>限制 380 MiB</td></tr></table>'}
queries.forEach((q,i)=>{const option=document.createElement('option');option.value=i;option.textContent=String(i+1).padStart(2,'0')+' '+q.label;select.appendChild(option)});function set(i){index=(i+queries.length)%queries.length;select.value=index;draw(queries[index])}document.getElementById('prev').onclick=()=>set(index-1);document.getElementById('next').onclick=()=>set(index+1);select.onchange=()=>set(Number(select.value));set(0);</script></main></body></html>'''
    html = template.replace("__DATA__", json.dumps(queries, ensure_ascii=False, separators=(",", ":"))).replace("__PEAK__", str(total_peak))
    html = html.replace("<h4>分阶段计时（插桩实测）</h4>", "<h4 style=\"display:none\"></h4>")
    html = html.replace("<table><tr><th>阶段</th>", "<table style=\"display:none\"><tr><th>阶段</th>")
    html = re.sub(r'<div class="note"><b>计时口径：</b>.*?</div>', "", html)
    (output / "query_viewer.html").write_text(html, encoding="utf-8")
    print(output / "query_viewer.html")


if __name__ == "__main__":
    main()


