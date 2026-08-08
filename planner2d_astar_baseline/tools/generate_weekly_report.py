from __future__ import annotations

import csv
import json
import statistics
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "latest_results" / "results_31_queries.csv"
QUERY_PATHS = ROOT / "latest_results" / "query_paths.json"
AREA_STATS = ROOT.parent / "planner2d_handoff_20260717" / "data" / "golf_area_stats_real2.csv"
OUTPUT = ROOT / "latest_results" / "路径规划项目周报_新地图与算法分析.docx"


def set_cell_shading(cell, fill: str) -> None:
    properties = cell._tc.get_or_add_tcPr()
    shading = OxmlElement("w:shd")
    shading.set(qn("w:fill"), fill)
    properties.append(shading)


def set_cell_border(cell, color="7F8C8D", size="10") -> None:
    properties = cell._tc.get_or_add_tcPr()
    borders = properties.first_child_found_in("w:tcBorders")
    if borders is None:
        borders = OxmlElement("w:tcBorders")
        properties.append(borders)
    for edge in ("top", "left", "bottom", "right"):
        tag = "w:" + edge
        element = borders.find(qn(tag))
        if element is None:
            element = OxmlElement(tag)
            borders.append(element)
        element.set(qn("w:val"), "single")
        element.set(qn("w:sz"), size)
        element.set(qn("w:space"), "0")
        element.set(qn("w:color"), color)


def set_cell_text(cell, text: str, bold=False, color=None, size=10.5) -> None:
    cell.text = ""
    paragraph = cell.paragraphs[0]
    paragraph.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = paragraph.add_run(text)
    run.bold = bold
    run.font.size = Pt(size)
    if color:
        run.font.color.rgb = RGBColor.from_string(color)
    cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER


def add_heading(document, text, level=1):
    paragraph = document.add_heading(text, level=level)
    paragraph.paragraph_format.space_before = Pt(10)
    paragraph.paragraph_format.space_after = Pt(5)
    return paragraph


def add_placeholder(document, title, hint, height_cm=5.0):
    table = document.add_table(rows=1, cols=1)
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    cell = table.cell(0, 0)
    cell.width = Cm(16.5)
    cell.height = Cm(height_cm)
    set_cell_border(cell, "7F8C8D", "12")
    set_cell_shading(cell, "F5F7F8")
    cell.text = ""
    p = cell.paragraphs[0]
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(18)
    r = p.add_run(f"【图片占位：{title}】")
    r.bold = True
    r.font.size = Pt(14)
    r.font.color.rgb = RGBColor(80, 80, 80)
    p2 = cell.add_paragraph()
    p2.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r2 = p2.add_run(hint)
    r2.italic = True
    r2.font.size = Pt(10)
    r2.font.color.rgb = RGBColor(110, 110, 110)
    document.add_paragraph()


def add_bullets(document, items):
    for item in items:
        p = document.add_paragraph(style="List Bullet")
        p.paragraph_format.space_after = Pt(2)
        p.add_run(item)


def add_table(document, headers, rows, widths=None):
    table = document.add_table(rows=1, cols=len(headers))
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    for i, header in enumerate(headers):
        set_cell_text(table.rows[0].cells[i], header, bold=True, color="FFFFFF")
        set_cell_shading(table.rows[0].cells[i], "365F91")
    for row in rows:
        cells = table.add_row().cells
        for i, value in enumerate(row):
            set_cell_text(cells[i], str(value))
    if widths:
        for row in table.rows:
            for i, width in enumerate(widths):
                row.cells[i].width = Cm(width)
    document.add_paragraph()
    return table


def pct(value, total):
    return f"{100.0 * value / max(1.0, total):.3f}%"


def main():
    rows = list(csv.DictReader(RESULTS.open(encoding="utf-8")))
    difficult_path = json.loads(QUERY_PATHS.read_text(encoding="utf-8"))[0]
    area_row = next(csv.DictReader(AREA_STATS.open(encoding="utf-8")))
    formal = [float(row["query_ms"]) for row in rows]
    formal_sorted = sorted(formal)
    difficult = rows[0]
    total_nodes = int(difficult["search_nodes"])
    closed_nodes = int(difficult["closed_nodes"])
    open_nodes = int(difficult["visualization_open_nodes"])
    untouched_nodes = total_nodes - closed_nodes - open_nodes
    peak_memory = max(float(row["peak_memory_mb"]) for row in rows)
    success = sum(row["path_found"] == "1" and row["collision_free"] == "1" for row in rows)
    box_area = lambda boxes: sum((box[2] - box[0]) * (box[3] - box[1]) for box in boxes)
    search_area = box_area(difficult_path["searchCells"])
    closed_area = box_area(difficult_path["expanded"])
    open_area = box_area(difficult_path["open"])
    untouched_area = max(0.0, search_area - closed_area - open_area)
    parent_nodes = len(difficult_path["pathNodes"])
    parent_area = box_area(difficult_path["pathNodes"])
    green_grass_area = float(area_row["green_grass_m2"])
    total_walkable_area = float(area_row["total_walkable_m2"])

    document = Document()
    section = document.sections[0]
    section.top_margin = Cm(2.0)
    section.bottom_margin = Cm(2.0)
    section.left_margin = Cm(2.2)
    section.right_margin = Cm(2.2)
    styles = document.styles
    styles["Normal"].font.name = "Microsoft YaHei"
    styles["Normal"]._element.rPr.rFonts.set(qn("w:eastAsia"), "Microsoft YaHei")
    styles["Normal"].font.size = Pt(10.5)

    title = document.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title.paragraph_format.space_before = Pt(30)
    run = title.add_run("路径规划项目周报")
    run.bold = True
    run.font.size = Pt(24)
    run.font.name = "Microsoft YaHei"
    subtitle = document.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    subtitle.add_run("新地图使用、阶段耗时、搜索节点占比与落地计划").font.size = Pt(14)
    document.add_paragraph()
    info = add_table(document, ["项目", "本周工作范围", "数据版本"], [[
        "高尔夫球场点云地图路径规划",
        "新地图接入、A*搜索统计、可视化与落地接口分析",
        "golf_course_real_preview2 / 31 queries",
    ]], [4.0, 7.0, 5.0])
    p = document.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.add_run("报告日期：2026年7月　　撰写人：__________").italic = True
    document.add_page_break()

    add_heading(document, "一、本周工作概述", 1)
    document.add_paragraph(
        "本周将实际高尔夫球场示意地图接入当前路径规划工程，并统一了地图语义：红色联合边界内为规划域；绿色草坪可通行且允许选择起终点；棕色陆地和灰色检修道路可通行但不作为起终点采样区；黄色沙坑是唯一不可通行障碍。"
    )
    add_bullets(document, [
        "完成 5 cm 占据地图、红色联合边界、草坪采样区域和沙坑障碍点云的统一坐标表达。",
        "搜索层保留多分辨率 SearchCell，节点宽度从 0.05 m 到 25.6 m；相邻节点使用A*扩展，边碰撞使用局部 DDA 检查。",
        f"完成 {len(rows)} 条查询验证，成功且 collision-free 为 {success}/{len(rows)}。",
        "查询页已支持全部 SearchCell、closed、open 和 parent 链分层显示，并提供节点数量与几何面积两种占比。",
    ])
    add_placeholder(document, "新地图总览", "建议插入：golf_course_real_preview2.png 或带红色联合边界的地图截图", 5.5)

    add_heading(document, "二、新地图的使用", 1)
    add_heading(document, "2.1 地图语义与数据流", 2)
    add_table(document, ["地图要素", "规划语义", "工程中的用途"], [
        ["红色联合边界", "规划域边界；外部不可通行", "生成 walkable mask，边界外直接视为 occupied"],
        ["绿色草坪", "可通行，可选起终点", "scenario.query_regions 采样起终点"],
        ["棕色陆地", "可通行，不可选起终点", "参与搜索，但不参与随机端点采样"],
        ["灰色检修道路", "可通行，不可选起终点", "参与搜索，不作为端点采样区"],
        ["黄色沙坑", "不可通行障碍", "写入 5 cm occupied point cloud，边碰撞时检查"],
    ], [3.5, 5.0, 8.0])
    document.add_paragraph(
        "需要强调：地图的最小几何分辨率是 5 cm，但搜索并不是在所有 5 cm 格点上平铺运行。搜索层使用多分辨率四叉树格，空旷区域保留较大的 SearchCell，障碍和端点附近再细化。这样既保留5 cm碰撞精度，又避免把整个地图膨胀成数十亿个搜索节点。"
    )
    add_placeholder(document, "地图语义分层图", "建议插入：绿色草坪、棕色陆地、灰色道路、黄色沙坑和红色联合边界的标注图", 5.0)
    add_heading(document, "2.2 当前验证结果", 2)
    add_table(document, ["指标", "结果"], [
        ["查询数量", f"{len(rows)} 条"],
        ["成功且碰撞安全", f"{success}/{len(rows)}"],
        ["正式查询平均时间", f"{statistics.mean(formal):.3f} ms"],
        ["正式查询 P50 / P95", f"{formal_sorted[len(formal_sorted)//2]:.3f} / {formal_sorted[int((len(formal_sorted)-1)*.95)]:.3f} ms"],
        ["正式查询最大值", f"{max(formal):.3f} ms"],
        ["进程峰值内存", f"{peak_memory:.3f} MiB"],
    ], [7.0, 9.5])

    add_heading(document, "三、各阶段时间拆分", 1)
    document.add_paragraph(
        "当前采用两次运行、两种计时口径：第一轮是正式运行，只保留粗粒度阶段边界计时；第二轮使用相同起终点进行诊断复跑，在各类操作周围读取高精度时钟。诊断结果用于分析耗时构成，不按比例反推正式时间。"
    )
    add_table(document, ["阶段", "困难查询示例", "解释"], [
        ["正式 query", f"{float(difficult['query_ms']):.3f} ms", "第一轮无细粒度插桩的正式规划时间"],
        ["诊断复跑总墙钟", f"{float(difficult['profile_total_ms']):.3f} ms", "第二轮细粒度测量的总时间，含测量扰动"],
        ["传播/搜索", f"{float(difficult['propagate_ms']):.3f} ms", "A* open 堆、节点关闭、邻居生成、边检查和松弛"],
        ["路径提取与验证", f"{float(difficult['path_extract_ms']):.3f} ms", "parent回溯与最终路径碰撞复核"],
        ["可视化复制", f"{float(difficult['visualization_extract_ms']):.3f} ms", "规划结束后复制全部状态供网页使用，不计入正式query"],
    ], [5.0, 4.0, 7.5])
    add_placeholder(document, "阶段耗时拆分图", "建议插入：从 query_viewer.html 截取的逐阶段耗时表或柱状图", 5.0)
    document.add_paragraph(
        "诊断表中的‘残差’不是一个算法步骤，而是诊断总时间减去已分类时间，主要包括时钟读取、循环控制、指标更新、初始化和未单独归类的控制分支。因为每个操作都插入了开始/结束时钟，诊断阶段的绝对数值不能直接当作正式运行的同等数值。"
    )

    add_heading(document, "四、搜索节点占比分析", 1)
    document.add_paragraph(
        "节点占比按 SearchCell 个数计算；区域占比按每个 SearchCell 的实际矩形面积求和。由于 SearchCell 是多分辨率的，两种比例不必相等。"
    )
    add_table(document, ["状态", "节点数", "节点占比", "覆盖面积 / m²", "面积占比"], [
        ["全部 SearchCell", f"{total_nodes:,}", "100%", f"{search_area:,.3f}", "100%"],
        ["closed", f"{closed_nodes:,}", pct(closed_nodes, total_nodes), f"{closed_area:,.3f}", pct(closed_area, search_area)],
        ["open", f"{open_nodes:,}", pct(open_nodes, total_nodes), f"{open_area:,.3f}", pct(open_area, search_area)],
        ["未触及", f"{untouched_nodes:,}", pct(untouched_nodes, total_nodes), f"{untouched_area:,.3f}", pct(untouched_area, search_area)],
        ["parent 链（closed子集）", f"{parent_nodes:,}", pct(parent_nodes, closed_nodes), f"{parent_area:,.3f}", pct(parent_area, closed_area)],
    ], [4.5, 3.0, 3.0, 3.5, 2.5])
    add_placeholder(document, "SearchCell状态占比图", "建议插入：节点数量占比与搜索区域面积占比的双柱状图", 5.0)
    document.add_paragraph(
        f"困难查询中 closed 占节点 {pct(closed_nodes, total_nodes)}，占搜索面积 {pct(closed_area, search_area)}；open 占节点 {pct(open_nodes, total_nodes)}，占面积 {pct(open_area, search_area)}。节点比例与面积比例不同不是错误，而是多分辨率搜索表示的直接结果。当前绿色草坪面积约 {green_grass_area:,.1f} m²，总可通行面积约 {total_walkable_area:,.1f} m²。"
    )

    add_heading(document, "五、改进展望", 1)
    add_bullets(document, [
        "地图层：将当前手工轮廓逐步替换为真实点云/栅格提取结果，并增加地图版本、坐标系、分辨率和障碍类别元数据。",
        "搜索层：继续评估 SearchCell 最大宽度、障碍附近细化阈值和启发式策略，比较节点数量、closed面积、查询时间和内存的共同变化。",
        "碰撞层：保留最终 5 cm supercover 复核；若机器人尺寸、姿态或速度进入模型，再增加机器人 footprint 和安全膨胀距离。",
        "性能层：正式运行继续使用无细粒度插桩版本；诊断复跑可改为多次取中位数，减少缓存和系统调度噪声。",
        "工程层：将规划器封装成接收地图、起点、终点和机器人参数的接口，输出带坐标系说明的路径及状态码。",
    ])
    add_placeholder(document, "优化前后对比图", "建议插入：不同SearchCell最大尺寸/细化策略下的时间、内存、节点数对比图", 5.0)

    add_heading(document, "六、最终落地还需要什么", 1)
    add_heading(document, "6.1 需要接收的信息", 2)
    add_table(document, ["输入", "最低要求", "说明"], [
        ["地图", "5 cm占据栅格或等价点云", "必须说明坐标原点、x/y方向、单位和地图版本"],
        ["规划域", "联合边界 polygon", "明确哪些区域允许规划，边界外默认不可通行"],
        ["障碍", "occupied点/栅格或障碍多边形", "当前沙坑属于障碍；后续可加入树、建筑、临时障碍"],
        ["起点/终点", "x,y坐标或设备坐标转换结果", "必须落在可选草坪区域且通过碰撞检查"],
        ["机器人参数", "半径/footprint及安全余量", "当前使用半径0.2 m，实际部署需确认"],
        ["运行约束", "最大时间、是否允许穿越道路/棕色区域", "把业务规则显式传给规划器"],
    ], [3.5, 5.5, 7.0])
    add_heading(document, "6.2 需要输出的信息", 2)
    add_bullets(document, [
        "路径坐标序列：至少输出规划坐标系下的 [(x1,y1), (x2,y2), ...]，单位为米。",
        "如果下游设备使用经纬度、地图像素或机器人局部坐标，还必须输出坐标变换参数或直接输出转换后的坐标。",
        "规划状态码：成功、起点无效、终点无效、无路、超时、碰撞复核失败等。",
        "可选诊断信息：路径长度、waypoint数量、查询时间、closed/open数量、碰撞复核结果；正式机器人运行不需要输出全部 SearchCell。",
    ])
    document.add_paragraph(
        "因此，最终落地的核心输出不是图片，而是带坐标系定义的路径坐标序列和状态码。网页可视化主要用于开发验收和问题定位。"
    )
    add_heading(document, "6.3 是否需要曲线优化", 2)
    document.add_paragraph(
        "需要，但不建议把曲线优化直接混入当前A*正确性验证。当前A*输出的是离散 SearchCell 中心连接形成的折线路径，适合验证‘能否到达、是否碰撞’；真实机器人执行通常还需要后处理。"
    )
    add_bullets(document, [
        "第一步：路径压缩，删除同一直线或可直接连接的冗余 waypoint。",
        "第二步：在保持障碍膨胀安全距离的前提下，使用折线倒角、Bezier/B-spline或样条曲线平滑。",
        "第三步：对平滑后的连续曲线再次进行 5 cm supercover 或更高密度采样碰撞检查。",
        "第四步：若机器人有最大曲率、最大速度、加速度约束，再进行时间参数化和运动学可行性检查。",
    ])
    document.add_paragraph(
        "曲线优化的输入是A*路径坐标，输出仍然是带坐标和时间参数的可执行轨迹；它不能用来修补一条本身穿越障碍的错误路径，必须建立在离散路径已通过碰撞复核的前提上。"
    )
    add_placeholder(document, "最终接口与曲线优化示意图", "建议插入：A*折线路径→曲线平滑→再次碰撞检查→机器人轨迹的流程图", 4.5)

    add_heading(document, "七、结论", 1)
    document.add_paragraph(
        "本周工作已经把新地图、搜索层、碰撞层和可视化统计连成一个可验证闭环。当前最重要的下一步不是继续堆叠可视化，而是确认真实设备的坐标系、机器人尺寸和轨迹执行接口；在此基础上，将A*输出的安全折线路径转换为经过再次碰撞检查的平滑轨迹。"
    )
    document.save(OUTPUT)
    print(OUTPUT)


if __name__ == "__main__":
    main()
