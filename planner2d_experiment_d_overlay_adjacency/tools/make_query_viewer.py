from __future__ import annotations

import csv
import base64
import json
import sys
from pathlib import Path
def number(row: dict[str, str], key: str) -> float:
    return float(row.get(key, 0) or 0)


def main() -> None:
    output = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs_pointcloud_batch")
    rows = list(csv.DictReader((output / "results_31_queries.csv").open(encoding="utf-8")))
    path_items = {item["id"]: item for item in json.loads((output / "query_paths.json").read_text(encoding="utf-8"))}
    boundary_rows = list(csv.DictReader(Path("../planner2d_handoff_20260717/data/boundary_xy_real2.csv").open(encoding="utf-8")))
    boundary = [[float(row["x_m"]), float(row["y_m"])] for row in boundary_rows]
    area_row = next(csv.DictReader(Path("../planner2d_handoff_20260717/data/golf_area_stats_real2.csv").open(encoding="utf-8")))
    green_grass_area = float(area_row["green_grass_m2"])
    total_walkable_area = float(area_row["total_walkable_m2"])
    preview_data = base64.b64encode((output / "golf_course_real_preview2.png").read_bytes()).decode("ascii")
    order = [rows[0]] + sorted(rows[1:], key=lambda row: number(row, "query_ms"), reverse=True)
    total_peak = max(number(row, "peak_memory_mb") for row in rows)

    # SVG uses a top-left origin; planning coordinates use a bottom-left origin.
    boundary_points = " ".join(f"{x},{290-y}" for x, y in boundary)
    grid = "".join(
        [f'<path d="M {x} 0 V 290"/>' for x in range(0, 541, 5)] +
        [f'<path d="M 0 {y} H 540"/>' for y in range(0, 291, 5)])
    (output / "occupancy_background.svg").write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 540 290">'
        f'<image href="data:image/png;base64,{preview_data}" x="0" y="0" width="540" height="290" '
        'preserveAspectRatio="none"/>'
        f'<defs><clipPath id="walkable"><polygon points="{boundary_points}"/></clipPath></defs>'
        f'<g clip-path="url(#walkable)" fill="none" stroke="#64748b" '
        f'stroke-opacity=".32" stroke-width=".18">{grid}</g>'
        f'<polygon points="{boundary_points}" fill="none" stroke="#c62828" stroke-width="1.0"/></svg>',
        encoding="utf-8")

    queries = []
    for position, row in enumerate(order):
        scenario_id = row["scenario"]
        if "difficult_lower_left_to_upper_right" in scenario_id:
            query_id = "difficult_lower_left_to_upper_right"
        else:
            query_id = "random_" + scenario_id.rsplit("_", 1)[-1]
        queries.append({
            "id": query_id,
            "label": "左下到右上困难查询" if position == 0 else query_id,
            "start": [number(row, "start_x"), number(row, "start_y")],
            "goal": [number(row, "goal_x"), number(row, "goal_y")],
            "pathPoints": path_items.get(query_id, {}).get("path", []),
            "narrowPoints": path_items.get(query_id, {}).get("narrow", []),
            "expandedCells": path_items.get(query_id, {}).get("expanded", []),
            "pathNodeCells": path_items.get(query_id, {}).get("pathNodes", []),
            "searchCells": path_items.get(query_id, {}).get("searchCells", []),
            "openCells": path_items.get(query_id, {}).get("open", []),
            "m": {key: number(row, column) for key, column in {
                "query": "query_ms", "propagate": "propagate_ms", "extract": "path_extract_ms",
                "visualizationMs": "visualization_extract_ms",
                "profileTotal": "profile_total_ms",
                "profileOverlay": "profile_endpoint_overlay_ms",
                "profileSearch": "profile_search_ms",
                "profileHeapPop": "profile_heap_pop_ms",
                "profileNode": "profile_node_processing_ms",
                "profileNeighborGeneration": "profile_neighbor_generation_ms",
                "profileNeighborFilter": "profile_neighbor_filter_ms",
                "profileCollision": "profile_collision_check_ms",
                "profileRelaxPush": "profile_relaxation_push_ms",
                "profileBacktrack": "profile_backtrack_ms",
                "profileValidation": "profile_final_validation_ms",
                "profileVisualization": "profile_visualization_ms",
                "profileClockSamples": "profile_clock_samples",
                "planningPeak": "planning_peak_memory_mb", "peak": "peak_memory_mb",
                "closed": "closed_nodes", "visualizedClosed": "visualization_closed_nodes",
                "visualizedOpen": "visualization_open_nodes", "pushes": "open_pushes",
                "pops": "open_pops", "queue": "max_queue_size", "los": "los_calls",
                "blocked": "los_blocked", "hierarchy": "los_hierarchy_nodes_visited",
                "edgeChecks": "adjacency_candidate_checks",
                "edgeCacheBuild": "edge_cache_build_ms",
                "edgeCacheHits": "edge_cache_hits",
                "onlineEdgeDda": "online_edge_dda_checks",
                "edgeCacheEntries": "edge_cache_entries",
                "edgeCacheFree": "edge_cache_free",
                "edgeCacheBlocked": "edge_cache_blocked",
                "edgeCacheMemory": "memory_edge_cache_bytes",
                "edgeCacheOuterMemory": "memory_edge_cache_outer_bytes",
                "edgeCacheStateMemory": "memory_edge_cache_state_bytes",
                "overlayBuild": "overlay_adjacency_build_ms",
                "overlayTempNodes": "overlay_temp_nodes",
                "overlayEntries": "overlay_adjacency_entries",
                "overlayBuildTests": "overlay_build_geometric_tests",
                "overlayAvoidedTests": "overlay_query_scan_tests_avoided",
                "overlayMemory": "memory_overlay_adjacency_bytes",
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
<style>body{margin:0;background:#eef2f7;color:#172033;font-family:Arial,"Microsoft YaHei",sans-serif}main{max-width:1500px;margin:auto;padding:18px}.toolbar,.layers{display:flex;gap:8px;align-items:center;flex-wrap:wrap;background:white;padding:12px;border:1px solid #d4dbe5;border-radius:8px}.layers{margin-top:8px;font-size:14px}.layers label{padding:4px 8px;background:#f8fafc;border-radius:5px}button,select{font-size:16px;padding:7px 12px}select{min-width:360px}.layout{display:grid;grid-template-columns:minmax(500px,1fr) minmax(520px,1fr);gap:14px;margin-top:14px}.panel{background:white;border:1px solid #d4dbe5;border-radius:8px;padding:14px}.map{position:relative;background:#fff;border:1px solid #cbd5e1;aspect-ratio:540/290;overflow:hidden}.map img,.map canvas{position:absolute;width:100%;height:100%;left:0;top:0}.map canvas{z-index:2}.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.card{background:#f8fafc;padding:9px;border-radius:5px}.card b{display:block;font-size:18px;margin-top:4px}.ok{color:#15803d}.bad{color:#b91c1c}table{width:100%;border-collapse:collapse;font-size:13px;margin-bottom:12px}th,td{padding:6px 8px;border-bottom:1px solid #e5e7eb;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#edf2f7}.note{background:#f8fafc;border-left:4px solid #64748b;padding:8px;line-height:1.55;margin:8px 0}@media(max-width:1000px){.layout{grid-template-columns:1fr}.cards{grid-template-columns:repeat(2,1fr)}}</style></head><body><main>
<h1>完整点云地图查询翻页报告</h1><div class="toolbar"><button id="prev">上一页</button><button id="next">下一页</button><select id="querySelect"></select><span id="page"></span></div><div class="layers"><b>搜索图层：</b><label><input id="showSearch" type="checkbox" checked> 全部 SearchCell</label><label><input id="showClosed" type="checkbox" checked> 全部 closed</label><label><input id="showOpen" type="checkbox" checked> 全部 open</label><label><input id="showParent" type="checkbox" checked> parent 链</label></div><div class="layout"><section class="panel"><h2 id="title"></h2><div class="map"><img src="occupancy_background.svg"><canvas id="canvas"></canvas></div><p>底图：红线内全部可通行；绿色草坪可选起终点；棕色陆地和灰色检修道路可通行但不选点；黄色沙坑是唯一障碍。紫灰细框：实际全部 SearchCell；浅蓝色：全部 closed；黄色搜索层：结束时全部 open；深蓝色：最终 parent 链；紫色：路径。图层可单独关闭，避免相互覆盖造成“只显示一部分”的错觉。</p></section><section class="panel"><div id="summary"></div><h3>具体操作与复杂度</h3><div id="operations"></div><h3>内存分解</h3><div id="memory"></div></section></div>
<script>const queries=__DATA__,boundary=__BOUNDARY__,totalPeak=__PEAK__,greenGrassArea=__GREEN_AREA__,totalWalkableArea=__WALKABLE_AREA__;let index=0;const select=document.getElementById('querySelect'),canvas=document.getElementById('canvas'),ctx=canvas.getContext('2d'),showSearch=document.getElementById('showSearch'),showClosed=document.getElementById('showClosed'),showOpen=document.getElementById('showOpen'),showParent=document.getElementById('showParent');const f=x=>Number(x).toLocaleString('zh-CN',{maximumFractionDigits:3}),area=boxes=>boxes.reduce((s,b)=>s+(b[2]-b[0])*(b[3]-b[1]),0);
function timingRows(m){const categorized=m.profileOverlay+m.profileHeapPop+m.profileNode+m.profileNeighborGeneration+m.profileNeighborFilter+m.profileCollision+m.profileRelaxPush+m.profileBacktrack+m.profileValidation+m.profileVisualization,residual=Math.max(0,m.profileTotal-categorized);return [['正式 query（无细粒度插桩）',m.query,'正式结果；不受下面诊断时钟影响'],['诊断复跑总墙钟',m.profileTotal,'相同起终点的第二次运行'],['端点定位与 overlay',m.profileOverlay,'诊断复跑，独占'],['heap pop',m.profileHeapPop,'诊断复跑，逐次累计'],['当前节点检查/关闭',m.profileNode,'诊断复跑，逐次累计'],['邻居生成',m.profileNeighborGeneration,'诊断复跑，逐扩展累计'],['邻居过滤',m.profileNeighborFilter,'诊断复跑，逐邻边累计'],['局部边碰撞 DDA',m.profileCollision,'诊断复跑，逐邻边累计'],['g 松弛与 heap push',m.profileRelaxPush,'诊断复跑，逐邻边累计'],['parent 回溯',m.profileBacktrack,'诊断复跑，独占'],['最终路径碰撞复核',m.profileValidation,'诊断复跑，独占'],['全量可视化复制',m.profileVisualization,'规划结束后，独占'],['计时调用/循环/未分类残差',residual,'总墙钟减已分类；时钟采样 '+f(m.profileClockSamples)+' 次']].map(r=>'<tr><td>'+r[0]+'</td><td>'+f(r[1])+'</td><td>'+r[2]+'</td></tr>').join('')}
function draw(q){const h=290;canvas.width=540;canvas.height=290;ctx.clearRect(0,0,canvas.width,canvas.height);ctx.save();ctx.translate(0,h);ctx.scale(1,-1);if(showSearch.checked){ctx.strokeStyle='rgba(76,29,149,.35)';ctx.lineWidth=.08;q.searchCells.forEach(b=>ctx.strokeRect(b[0],b[1],Math.max(.05,b[2]-b[0]),Math.max(.05,b[3]-b[1])))}if(showClosed.checked){ctx.fillStyle='rgba(14,165,233,.30)';q.expandedCells.forEach(b=>ctx.fillRect(b[0],b[1],Math.max(.05,b[2]-b[0]),Math.max(.05,b[3]-b[1])))}if(showOpen.checked){ctx.fillStyle='rgba(250,204,21,.48)';q.openCells.forEach(b=>ctx.fillRect(b[0],b[1],Math.max(.05,b[2]-b[0]),Math.max(.05,b[3]-b[1])))}if(showParent.checked){ctx.fillStyle='rgba(2,132,199,.90)';q.pathNodeCells.forEach(b=>ctx.fillRect(b[0],b[1],Math.max(.05,b[2]-b[0]),Math.max(.05,b[3]-b[1])))}ctx.strokeStyle='#7c3aed';ctx.lineWidth=0.7;ctx.beginPath();q.pathPoints.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));ctx.stroke();ctx.fillStyle='rgba(249,115,22,.70)';q.narrowPoints.forEach(p=>{ctx.beginPath();ctx.arc(p[0],p[1],1.2,0,Math.PI*2);ctx.fill()});for(const [p,c] of [[q.start,'#16a34a'],[q.goal,'#dc2626']]){ctx.fillStyle=c;ctx.beginPath();ctx.arc(p[0],p[1],2.5,0,Math.PI*2);ctx.fill()}ctx.restore();const m=q.m,logQ=Math.log2(Math.max(1,m.queue)),heap=(m.pushes+m.pops)*logQ,totalNodes=q.searchCells.length,closedNodes=q.expandedCells.length,openNodes=q.openCells.length,untouchedNodes=Math.max(0,totalNodes-closedNodes-openNodes),closedArea=area(q.expandedCells),openArea=area(q.openCells),parentArea=area(q.pathNodeCells),searchArea=area(q.searchCells),untouchedArea=Math.max(0,searchArea-closedArea-openArea),pct=(value,total)=>100*value/Math.max(1,total);document.getElementById('title').textContent='第 '+(index+1)+' 页：'+q.label;document.getElementById('page').textContent=(index+1)+' / '+queries.length;document.getElementById('summary').innerHTML='<div class="cards"><div class="card">正式纯规划时间<b>'+f(m.query)+' ms</b></div><div class="card">诊断复跑总时间<b>'+f(m.profileTotal)+' ms</b></div><div class="card">状态<b class="'+(q.found&&q.free?'ok':'bad')+'">'+(q.found&&q.free?'path OK':'CHECK')+'</b></div><div class="card">绿色草坪面积<b>'+f(greenGrassArea)+' m²</b></div><div class="card">总可通行面积<b>'+f(totalWalkableArea)+' m²</b></div><div class="card">全部 SearchCell<b>'+f(totalNodes)+' 个</b></div><div class="card">全部 closed<b>'+f(closedNodes)+' 个 / '+f(pct(closedNodes,totalNodes))+'%</b></div><div class="card">closed 覆盖面积<b>'+f(closedArea)+' m² / '+f(pct(closedArea,searchArea))+'%</b></div></div><p>start=('+f(q.start[0])+', '+f(q.start[1])+')，goal=('+f(q.goal[0])+', '+f(q.goal[1])+')</p>';document.getElementById('operations').innerHTML='<table><tr><th>指标</th><th>数值</th><th>计算/含义</th></tr><tr><td>SearchCell 总数</td><td>'+f(totalNodes)+'</td><td>全部实际搜索节点，未抽样</td></tr><tr><td>closed nodes N</td><td>'+f(m.closed)+'</td><td>导出 '+f(m.visualizedClosed)+'；一致性：'+(m.closed===m.visualizedClosed?'完整':'不一致')+'</td></tr><tr><td>搜索结束时 open</td><td>'+f(m.visualizedOpen)+'</td><td>全部显示，不抽样</td></tr><tr><td>open pushes / pops</td><td>'+f(m.pushes)+' / '+f(m.pops)+'</td><td>二叉堆入队/出队</td></tr><tr><td>max queue Q</td><td>'+f(m.queue)+'</td><td>log₂Q='+f(logQ)+'</td></tr><tr><td>heap 参考工作量</td><td>'+f(heap)+'</td><td>(pushes+pops)×log₂Q</td></tr><tr><td>local edge checks / blocked</td><td>'+f(m.edgeChecks)+' / '+f(m.blocked)+'</td><td>相邻A*边DDA检查</td></tr><tr><td>final supercover DDA</td><td>'+f(m.finalDda)+'</td><td>最终路径逐 cell 复核</td></tr></table><h4>SearchCell 状态占比</h4><table><tr><th>状态</th><th>节点数</th><th>节点占比</th><th>覆盖面积 / m²</th><th>面积占比</th></tr><tr><td>全部 SearchCell</td><td>'+f(totalNodes)+'</td><td>100%</td><td>'+f(searchArea)+'</td><td>100%</td></tr><tr><td>closed</td><td>'+f(closedNodes)+'</td><td>'+f(pct(closedNodes,totalNodes))+'%</td><td>'+f(closedArea)+'</td><td>'+f(pct(closedArea,searchArea))+'%</td></tr><tr><td>open</td><td>'+f(openNodes)+'</td><td>'+f(pct(openNodes,totalNodes))+'%</td><td>'+f(openArea)+'</td><td>'+f(pct(openArea,searchArea))+'%</td></tr><tr><td>未触及</td><td>'+f(untouchedNodes)+'</td><td>'+f(pct(untouchedNodes,totalNodes))+'%</td><td>'+f(untouchedArea)+'</td><td>'+f(pct(untouchedArea,searchArea))+'%</td></tr><tr><td>parent 链（closed 子集）</td><td>'+f(q.pathNodeCells.length)+'</td><td>'+f(pct(q.pathNodeCells.length,closedNodes))+'% of closed</td><td>'+f(parentArea)+'</td><td>'+f(pct(parentArea,closedArea))+'% of closed</td></tr></table><div class="note">节点占比按 SearchCell 个数统计；面积占比按每个 SearchCell 的实际 box 面积求和。由于多分辨率格子的边长不同，两种占比通常不会相等。</div><h4>逐阶段耗时：正式计时与独立诊断复跑</h4><table><tr><th>阶段</th><th>时间 / ms</th><th>口径</th></tr>'+timingRows(m)+'</table><div class="note"><b>计时方法：</b>正式 query_ms 先完成；之后相同查询额外复跑一次并开启细粒度时钟。因而诊断不会增加正式规划时间，但诊断数字本身包含读取高精度时钟的观察扰动，残差单独列出。</div><div class="note"><b>closed 面积大：</b>这里画的是多分辨率 SearchCell 的整个几何方块，不是 5 cm 点。一个 coarse closed 节点最多代表 25.6 m × 25.6 m；启发式 f=g+h 相近、绕沙坑和边界产生分支时，A* 会关闭一条有宽度的搜索带，而不是只关闭最终路径上的节点。</div>';document.getElementById('memory').innerHTML='<table><tr><th>结构</th><th>MiB</th><th>用途</th></tr><tr><td>碰撞 bitset + 层级摘要</td><td>78.792</td><td>必须</td></tr><tr><td>SearchCell capacity</td><td>72.000</td><td>必须</td></tr><tr><td>邻接外层 + ID</td><td>43.627</td><td>当前实现</td></tr><tr><td>bins</td><td>4.504</td><td>邻居定位</td></tr><tr><td>截至规划结束的进程峰值</td><td>'+f(m.planningPeak)+'</td><td>在全量状态复制前读取</td></tr><tr><td>报告构建后进程峰值</td><td>'+f(m.peak)+'</td><td>包含全量可视化数组</td></tr><tr><td>批处理总峰值</td><td>'+f(totalPeak)+'</td><td>31 个查询报告累计持有</td></tr></table>'}
queries.forEach((q,i)=>{const option=document.createElement('option');option.value=i;option.textContent=String(i+1).padStart(2,'0')+' '+q.label;select.appendChild(option)});function set(i){index=(i+queries.length)%queries.length;select.value=index;draw(queries[index])}document.getElementById('prev').onclick=()=>set(index-1);document.getElementById('next').onclick=()=>set(index+1);select.onchange=()=>set(Number(select.value));[showSearch,showClosed,showOpen,showParent].forEach(e=>e.onchange=()=>draw(queries[index]));set(0);</script></main></body></html>'''
    html = template.replace("__DATA__", json.dumps(queries, ensure_ascii=False, separators=(",", ":"))).replace("__BOUNDARY__", json.dumps(boundary, separators=(",", ":"))).replace("__PEAK__", str(total_peak)).replace("__GREEN_AREA__", str(green_grass_area)).replace("__WALKABLE_AREA__", str(total_walkable_area))
    html = html.replace("完整点云地图查询翻页报告", "实验 D：边缓存 + endpoint overlay 邻接预构建")
    first = rows[0]
    experiment_summary = f'''<section class="panel"><h2>实验 D 单变量统计</h2><table>
<tr><th>指标</th><th>数值</th><th>含义</th></tr>
<tr><td>静态边缓存总容量</td><td>{number(first, "memory_edge_cache_bytes") / 1048576:.3f} MiB</td><td>包含外层vector对象和内部1-byte状态</td></tr>
<tr><td>困难查询overlay构建</td><td>{number(first, "overlay_adjacency_build_ms"):.3f} ms</td><td>在线query内只执行一次</td></tr>
<tr><td>困难查询临时节点/邻接记录</td><td>{int(number(first, "overlay_temp_nodes")):,} / {int(number(first, "overlay_adjacency_entries")):,}</td><td>预构建的双向拓扑记录</td></tr>
<tr><td>困难查询避免重复扫描</td><td>{int(number(first, "overlay_query_scan_tests_avoided")):,}</td><td>原B会在每次邻居生成中扫描全部临时节点</td></tr>
<tr><td>31次避免重复扫描</td><td>{sum(number(row, "overlay_query_scan_tests_avoided") for row in rows):,.0f}</td><td>单变量优化的直接工作量指标</td></tr>
<tr><td>困难查询overlay邻接内存</td><td>{number(first, "memory_overlay_adjacency_bytes") / 1024:.3f} KiB</td><td>查询结束时的估算容量</td></tr>
<tr><td>查询边碰撞规则</td><td>静态缓存 + 动态在线DDA</td><td>与实验B完全相同</td></tr>
</table></section>'''
    html = html.replace("</main>", experiment_summary + "</main>")
    (output / "query_viewer.html").write_text(html, encoding="utf-8")
    print(output / "query_viewer.html")


if __name__ == "__main__":
    main()






