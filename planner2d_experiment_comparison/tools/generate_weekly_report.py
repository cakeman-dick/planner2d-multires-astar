from __future__ import annotations

import csv
import json
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[2]
COMPARISON = ROOT / "planner2d_experiment_comparison/latest_results"
OUTPUT = ROOT / "output/docx/柳思宇_20260802_路径规划项目周报.docx"


def set_east_asia(run, font: str = "Microsoft YaHei") -> None:
    run.font.name = font
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), font)


def set_repeat_table_header(row) -> None:
    tr_pr = row._tr.get_or_add_trPr()
    repeat = OxmlElement("w:tblHeader")
    repeat.set(qn("w:val"), "true")
    tr_pr.append(repeat)


def shade(cell, color: str) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    fill = OxmlElement("w:shd")
    fill.set(qn("w:fill"), color)
    tc_pr.append(fill)


def set_cell(cell, text: str, *, bold: bool = False, color: str = "172033") -> None:
    cell.text = ""
    paragraph = cell.paragraphs[0]
    run = paragraph.add_run(str(text))
    run.bold = bold
    run.font.size = Pt(9)
    run.font.color.rgb = RGBColor.from_string(color)
    set_east_asia(run)
    cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER


def add_table(document: Document, headers: list[str], rows: list[list[str]], widths=None):
    table = document.add_table(rows=1, cols=len(headers))
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_repeat_table_header(table.rows[0])
    for index, header in enumerate(headers):
        set_cell(table.rows[0].cells[index], header, bold=True, color="FFFFFF")
        shade(table.rows[0].cells[index], "365F91")
    for row_index, row in enumerate(rows):
        cells = table.add_row().cells
        for index, value in enumerate(row):
            set_cell(cells[index], value)
            if row_index % 2:
                shade(cells[index], "F4F7FA")
    if widths:
        for row in table.rows:
            for index, width in enumerate(widths):
                row.cells[index].width = Cm(width)
    document.add_paragraph()
    return table


def add_heading(document: Document, text: str, level: int = 1) -> None:
    paragraph = document.add_heading(level=level)
    paragraph.paragraph_format.space_before = Pt(10 if level == 1 else 6)
    paragraph.paragraph_format.space_after = Pt(5)
    run = paragraph.add_run(text)
    set_east_asia(run)


def add_paragraph(document: Document, text: str, *, bold_prefix: str = "") -> None:
    paragraph = document.add_paragraph()
    paragraph.paragraph_format.line_spacing = 1.35
    paragraph.paragraph_format.space_after = Pt(5)
    if bold_prefix and text.startswith(bold_prefix):
        first = paragraph.add_run(bold_prefix)
        first.bold = True
        set_east_asia(first)
        rest = paragraph.add_run(text[len(bold_prefix):])
        set_east_asia(rest)
    else:
        run = paragraph.add_run(text)
        set_east_asia(run)


def add_bullets(document: Document, items: list[str]) -> None:
    for item in items:
        paragraph = document.add_paragraph(style="List Bullet")
        paragraph.paragraph_format.line_spacing = 1.25
        paragraph.paragraph_format.space_after = Pt(3)
        run = paragraph.add_run(item)
        set_east_asia(run)


def add_note(document: Document, text: str) -> None:
    table = document.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    cell = table.cell(0, 0)
    shade(cell, "FFF7E6")
    set_cell(cell, text, color="6B3B00")
    cell.paragraphs[0].paragraph_format.line_spacing = 1.3
    document.add_paragraph()


def add_picture(document: Document, path: Path, width_cm: float, caption: str) -> None:
    paragraph = document.add_paragraph()
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    paragraph.add_run().add_picture(str(path), width=Cm(width_cm))
    caption_p = document.add_paragraph()
    caption_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    caption_p.paragraph_format.space_after = Pt(6)
    run = caption_p.add_run(caption)
    run.italic = True
    run.font.size = Pt(8.5)
    run.font.color.rgb = RGBColor(90, 100, 115)
    set_east_asia(run)


def add_page_number(section) -> None:
    footer = section.footer
    paragraph = footer.paragraphs[0]
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = paragraph.add_run("第 ")
    set_east_asia(run)
    field = OxmlElement("w:fldSimple")
    field.set(qn("w:instr"), "PAGE")
    paragraph._p.append(field)
    run = paragraph.add_run(" 页")
    set_east_asia(run)


def load_first(path: Path) -> dict[str, str]:
    return next(csv.DictReader(path.open(encoding="utf-8-sig")))


def main() -> None:
    summary_rows = list(csv.DictReader((COMPARISON / "summary.csv").open(encoding="utf-8-sig")))
    summary = {row["variant"]: row for row in summary_rows}
    baseline = load_first(ROOT / "planner2d_astar_baseline/latest_results/results_31_queries.csv")
    b = load_first(ROOT / "planner2d_experiment_b_edge_cache/latest_results/results_31_queries.csv")
    c = load_first(ROOT / "planner2d_experiment_c_alt/latest_results/results_31_queries.csv")
    d = load_first(ROOT / "planner2d_experiment_d_overlay_adjacency/latest_results/results_31_queries.csv")
    d_rows = list(csv.DictReader((ROOT / "planner2d_experiment_d_overlay_adjacency/latest_results/results_31_queries.csv").open(encoding="utf-8-sig")))

    number = lambda row, key: float(row.get(key, 0) or 0)
    integer = lambda row, key: int(float(row.get(key, 0) or 0))
    d_total_avoided = sum(integer(row, "overlay_query_scan_tests_avoided") for row in d_rows)
    b_gain = number(summary["B_edge_cache"], "speedup_vs_baseline_percent")
    c_gain = number(summary["C_ALT"], "speedup_vs_baseline_percent")
    d_gain = number(summary["D_overlay_adjacency"], "speedup_vs_baseline_percent")
    d_vs_b = 100.0 * (1.0 - number(summary["D_overlay_adjacency"], "mean_query_median_ms") /
                      number(summary["B_edge_cache"], "mean_query_median_ms"))
    baseline_peak_memory = number(summary["baseline"], "peak_memory_mb")
    b_peak_memory = number(summary["B_edge_cache"], "peak_memory_mb")
    c_peak_memory = number(summary["C_ALT"], "peak_memory_mb")
    d_peak_memory = number(summary["D_overlay_adjacency"], "peak_memory_mb")
    b_memory_delta = b_peak_memory - baseline_peak_memory
    d_memory_delta = d_peak_memory - baseline_peak_memory

    document = Document()
    section = document.sections[0]
    section.page_height = Cm(29.7)
    section.page_width = Cm(21.0)
    section.top_margin = Cm(1.8)
    section.bottom_margin = Cm(1.7)
    section.left_margin = Cm(2.0)
    section.right_margin = Cm(2.0)
    add_page_number(section)

    normal = document.styles["Normal"]
    normal.font.name = "Microsoft YaHei"
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
    normal.font.size = Pt(10.5)
    for style_name in ["Title", "Heading 1", "Heading 2", "Heading 3"]:
        style = document.styles[style_name]
        style.font.name = "Microsoft YaHei"
        style._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
        style.font.color.rgb = RGBColor(23, 32, 51)

    title = document.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title.paragraph_format.space_before = Pt(70)
    run = title.add_run("路径规划项目周报")
    run.bold = True
    run.font.size = Pt(26)
    run.font.color.rgb = RGBColor(30, 64, 110)
    set_east_asia(run)
    subtitle = document.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = subtitle.add_run("静态边缓存、ALT启发式与endpoint overlay邻接优化")
    run.font.size = Pt(15)
    set_east_asia(run)
    document.add_paragraph()
    add_table(document, ["姓名", "报告日期", "实验版本", "验证规模"], [[
        "柳思宇", "2026年8月2日", "Baseline / B / C / D", "31查询 × 30轮 × 4版本",
    ]], [3.2, 4.2, 4.7, 4.7])
    add_note(document, "核心结论：实验B通过缓存静态边状态降低碰撞检查成本；实验D进一步预构建endpoint overlay邻接拓扑。两者均不改变A*扩展结果和路径，D在30轮基准中相对baseline提升33.3%。实验C的ALT下界在当前地图上过弱，未形成有效优化。")
    add_paragraph(
        document,
        f"总内存说明：统一基准测得完整进程峰值内存分别为Baseline {baseline_peak_memory:.2f} MiB、实验B {b_peak_memory:.2f} MiB、实验C {c_peak_memory:.2f} MiB、实验D {d_peak_memory:.2f} MiB，所有版本均低于31 MiB。最大值为实验B，相对Baseline仅增加{b_memory_delta:.2f} MiB（{100.0 * b_memory_delta / baseline_peak_memory:.1f}%）；当前推荐的实验D总峰值为{d_peak_memory:.2f} MiB，增加{d_memory_delta:.2f} MiB（{100.0 * d_memory_delta / baseline_peak_memory:.1f}%）。因此，本周优化没有造成内存量级增长，时间收益是在少量、可控的内存增量下取得的。",
        bold_prefix="总内存说明：",
    )
    add_picture(document, COMPARISON / "chart_query_median.png", 16.5,
                "图1  四版本31个查询的逐查询中位数均值")
    document.add_page_break()

    add_heading(document, "一、本周工作与实验目标", 1)
    add_paragraph(document, "本周不再重复新地图绘制和SearchCell可视化工作，而是在已经稳定的普通A* baseline上，针对实测热点进行单变量优化。研究目标分为两类：一是减少每个扩展节点的固定工作量；二是尝试通过更强启发式减少closed节点数量。")
    add_bullets(document, [
        "实验B：将静态base SearchCell邻接边的5 cm DDA碰撞结果离线缓存。",
        "实验C：保持在线边DDA，只把欧氏启发式增强为8地标ALT下界。",
        "实验D：以B为基础，在每次query开始时预构建endpoint overlay邻接拓扑。",
        "建立统一基准：每个版本预热5轮，对固定31组查询正式重复30轮并绑定同一CPU核心。",
    ])
    add_heading(document, "1.1 控制变量与计时口径", 2)
    add_table(document, ["保持不变的项目", "统一口径"], [
        ["地图与占据表达", "540 m × 290 m地图；5 cm占据分辨率；同一联合边界和沙坑障碍"],
        ["搜索图", "69,849个base SearchCell；398,890条有向静态邻接记录"],
        ["查询", "困难查询 + 30组固定随机查询；随机种子20260714"],
        ["算法正确性", "普通最优A*；最终路径逐段5 cm supercover DDA复核"],
        ["正式query_ms", "包含endpoint overlay、搜索、parent回溯和最终复核；不含网页可视化复制"],
    ], [5.0, 11.8])
    add_note(document, "短查询只有亚毫秒至数毫秒，单次值容易受缓存和调度影响。因此本周结论使用30轮中位数与P95；细粒度诊断复跑只用于解释热点。")

    add_heading(document, "二、实验B：静态邻接边碰撞缓存", 1)
    add_heading(document, "2.1 实现方法", 2)
    add_paragraph(document, "Baseline在每次扩展节点时，对相邻SearchCell中心连线执行5 cm DDA。地图和base邻接图保持静态，同一条base-to-base边在不同query中的碰撞结果不会变化。实验B在邻接表构建后执行一次相同DDA，并以与adjacency相同的下标保存free/blocked状态。")
    add_paragraph(document, "涉及动态起终点overlay的边仍在线DDA，最终路径也继续独立复核。因此B只改变碰撞结果的获取方式，不改变图、边权、启发式或A*顺序。")
    add_table(document, ["B指标", "结果", "说明"], [
        ["静态有向边", f"{integer(b, 'edge_cache_entries'):,}", "与adjacency一一对齐"],
        ["free / blocked", f"{integer(b, 'edge_cache_free'):,} / {integer(b, 'edge_cache_blocked'):,}", "blocked占4.79%"],
        ["31查询缓存命中", "280,268次", "静态base-to-base边"],
        ["31查询动态在线DDA", "3,533次", "仅endpoint overlay相关边"],
        ["离线预处理", f"{number(b, 'edge_cache_build_ms'):.3f} ms", "不计入在线query"],
        ["缓存完整容量", f"{number(b, 'memory_edge_cache_bytes') / 1048576:.3f} MiB", "外层vector对象1.599 MiB + 状态0.380 MiB"],
    ], [5.0, 4.2, 7.6])
    add_heading(document, "2.2 实验结果", 2)
    add_paragraph(document, f"B的逐查询中位数均值为{number(summary['B_edge_cache'], 'mean_query_median_ms'):.3f} ms，相对baseline的{number(summary['baseline'], 'mean_query_median_ms'):.3f} ms提升{b_gain:.1f}%。困难查询中位数由{number(summary['baseline'], 'difficult_median_ms'):.3f} ms降至{number(summary['B_edge_cache'], 'difficult_median_ms'):.3f} ms。closed、push、pop和路径长度均与baseline一致，说明收益来自单个扩展节点成本下降。")
    document.add_page_break()

    add_heading(document, "三、实验C：ALT地标启发式", 1)
    add_heading(document, "3.1 设计目的", 2)
    add_paragraph(document, "欧氏启发式只反映目标方向，不反映障碍导致的绕行。实验C选择8个确定性地标，预计算地标到base SearchCell的图距离，并使用 h_ALT(v,t)=max_L |d(L,v)-d(L,t)|，最终取 h=max(h_Euclidean,h_ALT)。查询边碰撞仍保持在线DDA。")
    add_heading(document, "3.2 为什么没有产生收益", 2)
    add_bullets(document, [
        "为兼容动态endpoint overlay并保持可采纳性，地标距离在放宽碰撞边的拓扑图上计算，障碍绕行信息被削弱。",
        "25.6 m粗SearchCell的半对角线约18.1 m；两端overlay修正最保守时需扣除约72.4 m，许多ALT项归零。",
        "当前地图较开阔，静态blocked边只占4.79%，合法图距离本来就接近欧氏距离。",
        "每次启发式还要读取最多8个地标项；closed没有显著下降时，这部分计算成为纯额外开销。",
    ])
    add_table(document, ["C指标", "结果", "判断"], [
        ["ALT预处理", f"{number(c, 'alt_build_ms'):.3f} ms", "高于B"],
        ["距离表", f"{number(c, 'memory_alt_bytes') / 1048576:.3f} MiB", "8×base节点×float"],
        ["总closed", f"{integer(summary['C_ALT'], 'total_closed'):,}", "仅比baseline少8个"],
        ["逐查询中位数均值", f"{number(summary['C_ALT'], 'mean_query_median_ms'):.3f} ms", f"相对baseline {c_gain:.1f}%"],
        ["困难查询中位数", f"{number(summary['C_ALT'], 'difficult_median_ms'):.3f} ms", "慢于baseline"],
    ], [5.0, 4.0, 7.8])
    add_note(document, "结论不是“ALT普遍无效”，而是当前严格可采纳、兼容动态overlay的保守ALT在这张开阔地图上不够强。继续单纯增加地标只会增加计算量，不建议合入当前版本。")

    add_heading(document, "四、实验D：endpoint overlay邻接预构建", 1)
    add_heading(document, "4.1 热点与实现", 2)
    add_paragraph(document, "B降低碰撞检查后，邻居生成成为新的主要热点。原queryNeighborCells()在每次扩展时都会遍历本次query的全部临时SearchCell，并重复调用areAdjacent()和线性去重。实验D在起点和终点细化完成后，只构建一次overlay-to-base和overlay-to-overlay邻接表；后续扩展直接读取。")
    add_paragraph(document, "D仍使用B的静态边缓存；所有动态overlay边仍在线5 cm DDA。预构建的只是拓扑关系，不是碰撞状态，因此控制变量保持单一。")
    add_table(document, ["D工作量指标", "困难查询", "31查询合计"], [
        ["临时overlay节点", f"{integer(d, 'overlay_temp_nodes')}", "每个query为26至56个"],
        ["overlay邻接记录", f"{integer(d, 'overlay_adjacency_entries')}", "query结束即释放"],
        ["避免重复临时节点扫描", f"{integer(d, 'overlay_query_scan_tests_avoided'):,}", f"{d_total_avoided:,}"],
        ["overlay构建时间", f"{number(d, 'overlay_adjacency_build_ms'):.3f} ms", "已包含在正式query中"],
        ["overlay邻接内存", f"{number(d, 'memory_overlay_adjacency_bytes') / 1024:.3f} KiB", "困难查询估算容量"],
    ], [6.0, 4.6, 6.2])
    add_picture(document, COMPARISON / "experiment_d_query.png", 16.5,
                "图2  实验D困难查询：地图、全部SearchCell、closed/open、parent链与路径")
    document.add_page_break()

    add_heading(document, "五、统一30轮实验结果", 1)
    add_picture(document, COMPARISON / "chart_query_median.png", 16.5,
                "图3  四版本31个逐查询中位数的均值")
    add_picture(document, COMPARISON / "chart_difficult.png", 16.5,
                "图4  左下到右上困难查询中位数")
    add_table(document, ["版本", "逐查询中位数均值/ms", "全部样本P95/ms", "困难查询/ms", "相对baseline", "总closed"], [
        ["Baseline", f"{number(summary['baseline'], 'mean_query_median_ms'):.3f}", f"{number(summary['baseline'], 'p95_all_samples_ms'):.3f}", f"{number(summary['baseline'], 'difficult_median_ms'):.3f}", "基准", f"{integer(summary['baseline'], 'total_closed'):,}"],
        ["实验B", f"{number(summary['B_edge_cache'], 'mean_query_median_ms'):.3f}", f"{number(summary['B_edge_cache'], 'p95_all_samples_ms'):.3f}", f"{number(summary['B_edge_cache'], 'difficult_median_ms'):.3f}", f"+{b_gain:.1f}%", f"{integer(summary['B_edge_cache'], 'total_closed'):,}"],
        ["实验C", f"{number(summary['C_ALT'], 'mean_query_median_ms'):.3f}", f"{number(summary['C_ALT'], 'p95_all_samples_ms'):.3f}", f"{number(summary['C_ALT'], 'difficult_median_ms'):.3f}", f"{c_gain:.1f}%", f"{integer(summary['C_ALT'], 'total_closed'):,}"],
        ["实验D", f"{number(summary['D_overlay_adjacency'], 'mean_query_median_ms'):.3f}", f"{number(summary['D_overlay_adjacency'], 'p95_all_samples_ms'):.3f}", f"{number(summary['D_overlay_adjacency'], 'difficult_median_ms'):.3f}", f"+{d_gain:.1f}%", f"{integer(summary['D_overlay_adjacency'], 'total_closed'):,}"],
    ], [3.1, 3.2, 2.6, 2.6, 2.5, 2.4])
    add_paragraph(document, f"D相对B仍提升{d_vs_b:.1f}%，困难查询提升21.0%。B和D的总closed均为97,201，open push/pop也均为157,031/150,522；这证明D没有减少搜索节点，而是消除了重复邻接拓扑判断。")
    add_heading(document, "5.1 诊断复跑解释", 2)
    add_table(document, ["版本", "邻居生成/ms", "邻居过滤/ms", "碰撞检查/ms", "诊断总墙钟/ms"], [
        ["Baseline", f"{number(baseline, 'profile_neighbor_generation_ms'):.3f}", f"{number(baseline, 'profile_neighbor_filter_ms'):.3f}", f"{number(baseline, 'profile_collision_check_ms'):.3f}", f"{number(baseline, 'profile_total_ms'):.3f}"],
        ["实验B", f"{number(b, 'profile_neighbor_generation_ms'):.3f}", f"{number(b, 'profile_neighbor_filter_ms'):.3f}", f"{number(b, 'profile_collision_check_ms'):.3f}", f"{number(b, 'profile_total_ms'):.3f}"],
        ["实验D", f"{number(d, 'profile_neighbor_generation_ms'):.3f}", f"{number(d, 'profile_neighbor_filter_ms'):.3f}", f"{number(d, 'profile_collision_check_ms'):.3f}", f"{number(d, 'profile_total_ms'):.3f}"],
    ], [3.6, 3.2, 3.2, 3.2, 3.6])
    add_note(document, "B把困难查询碰撞检查从3.347 ms降到约1.158 ms；D再把邻居生成从约2.716 ms降到1.584 ms。诊断值包含逐操作时钟扰动，只用于确认优化对应的热点。")

    add_heading(document, "六、正确性、适用条件与结论", 1)
    add_table(document, ["检查项", "结果"], [
        ["四版本碰撞安全", "30轮中每轮均31/31 path_found且collision_free"],
        ["路径长度", "B、C、D相对baseline逐查询一致"],
        ["B/D搜索工作量", "closed、push、pop一致"],
        ["D可视化", "完整SearchCell、closed、open、parent链和路径均保留"],
    ], [6.0, 10.8])
    add_heading(document, "6.1 各方案特点", 2)
    add_bullets(document, [
        "Baseline最简单，不需要额外缓存，适合地图频繁整体变化或只规划极少次数的场景。",
        "实验B适合静态地图上的重复规划；地图障碍更新后必须重建或局部失效边缓存。",
        "实验C当前不采用；它保留了普通A*最优性，但启发式信息不足且增加查询计算。",
        "实验D是当前推荐版本；它继承B，并针对动态endpoint overlay的重复拓扑计算继续优化。",
    ])
    add_heading(document, "6.2 下一步", 2)
    add_bullets(document, [
        "将D作为后续工程baseline，并补充地图更新时的边缓存失效机制。",
        "评估indexed heap/decrease-key：当前31查询存在53,321次非closed pop，可继续减少重复堆项。",
        "对长距离查询单独研究严格终止条件下的双向A*，目标是减少closed数量，而不牺牲最优性。",
        "路径压缩和曲线平滑作为输出/轨迹层单独验证，不能混入本次全局搜索性能结论。",
    ])
    add_note(document, "本周最终结论：实验B和D是与当前项目结构高度匹配、能被数据验证且不改变规划正确性的优化；C作为负向实验明确排除了“继续增加ALT地标”这一低收益方向。")

    add_heading(document, "附录：结果位置", 1)
    add_table(document, ["内容", "相对工作区路径"], [
        ["统一对比页", "planner2d_experiment_comparison/latest_results/comparison.html"],
        ["30轮汇总", "planner2d_experiment_comparison/latest_results/summary.csv"],
        ["逐查询统计", "planner2d_experiment_comparison/latest_results/per_query.csv"],
        ["实验D查询页", "planner2d_experiment_d_overlay_adjacency/latest_results/query_viewer.html"],
        ["实验D源码", "planner2d_experiment_d_overlay_adjacency/"],
    ], [5.0, 11.8])

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    document.save(OUTPUT)
    print(OUTPUT)


if __name__ == "__main__":
    main()
