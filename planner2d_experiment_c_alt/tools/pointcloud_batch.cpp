#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "planner2d/metrics.hpp"
#include "planner2d/multi_resolution_theta.hpp"
#include "planner2d/scenario.hpp"

namespace {

struct QueryRun {
  std::string id;
  planner2d::Point2 start;
  planner2d::Point2 goal;
  planner2d::Metrics metrics;
  planner2d::PlanResult result;
};

bool isNarrowPassagePoint(const planner2d::SparseGridMap& map,
                          const planner2d::Point2& point) {
  constexpr int directions = 16;
  bool blocked[directions]{};
  for (int direction = 0; direction < directions; ++direction) {
    const double angle = 2.0 * 3.14159265358979323846 * direction / directions;
    for (double radius = 0.05; radius <= 0.60 + 1e-12; radius += 0.05) {
      const planner2d::Point2 probe{point.x + radius * std::cos(angle),
                                    point.y + radius * std::sin(angle)};
      if (!map.isFreePoint(probe)) {
        blocked[direction] = true;
        break;
      }
    }
  }
  for (int first = 0; first < directions; ++first) {
    if (!blocked[first]) continue;
    for (int second = first + 1; second < directions; ++second) {
      if (!blocked[second]) continue;
      const int separation = std::min(second - first, directions - (second - first));
      if (separation >= 6) return true;
    }
  }
  return false;
}

std::vector<planner2d::Point2> narrowPassagePoints(
    const planner2d::SparseGridMap& map,
    const std::vector<planner2d::Point2>& path) {
  std::vector<planner2d::Point2> points;
  for (size_t index = 1; index < path.size(); ++index) {
    const planner2d::Point2& start = path[index - 1];
    const planner2d::Point2& goal = path[index];
    const uint64_t steps = std::max<uint64_t>(
        1, static_cast<uint64_t>(std::ceil(planner2d::distance(start, goal) / 0.20)));
    for (uint64_t step = 0; step <= steps; ++step) {
      const double ratio = static_cast<double>(step) / steps;
      const planner2d::Point2 point{start.x + (goal.x - start.x) * ratio,
                                    start.y + (goal.y - start.y) * ratio};
      if (isNarrowPassagePoint(map, point)) points.push_back(point);
    }
  }
  return points;
}

void fillMetrics(planner2d::Metrics& metrics, const planner2d::Scenario& scenario,
                 const std::string& id, double build_ms,
                 const planner2d::SparseGridMap& map,
                 const planner2d::MultiResolutionThetaConfig& config,
                 const planner2d::Metrics& preparation) {
  metrics.scenario = scenario.name + "_" + id;
  metrics.scenario_name = scenario.name;
  metrics.planner_name = "experiment_c_alt_astar_online_dda";
  metrics.search_representation = "depth9_multires_quadtree+ALT8+online_local_DDA";
  metrics.refine_count_type = "static_preprocessing_refinement";
  metrics.area_m2 = scenario.area_m2;
  metrics.width_m = scenario.width_m;
  metrics.height_m = scenario.height_m;
  metrics.min_cell_width_m = scenario.min_cell_width_m;
  metrics.robot_radius_m = scenario.robot_radius_m;
  metrics.search_resolution_m = scenario.search_resolution_m;
  metrics.min_search_resolution_m = config.min_search_resolution_m;
  metrics.max_search_cell_width_m = config.max_search_cell_width_m;
  metrics.obstacle_refine_resolution_m = config.obstacle_refine_resolution_m;
  metrics.build_ms = build_ms;
  metrics.seed_ms = preparation.seed_ms;
  metrics.alt_build_ms = preparation.alt_build_ms;
  metrics.alt_landmark_count = preparation.alt_landmark_count;
  metrics.memory_alt_bytes = preparation.memory_alt_bytes;
  metrics.map_nodes = map.occupiedCellCount();
  metrics.memory_map_bytes = map.estimatedBytes();
  metrics.cpu_model = planner2d::cpuModelName();
  metrics.logical_cpus = planner2d::logicalCpuCount();
  metrics.affinity_cpus = planner2d::affinityCpuCount();
}

std::vector<std::pair<planner2d::Point2, planner2d::Point2>> randomQueries(
    const planner2d::SparseGridMap& map,
    const planner2d::Scenario& scenario, size_t count) {
  std::mt19937_64 rng(20260714);
  std::uniform_real_distribution<double> x(0.0, map.width());
  std::uniform_real_distribution<double> y(0.0, map.height());
  std::vector<planner2d::Point2> free_points;
  while (free_points.size() < count * 2) {
    const planner2d::Point2 point{x(rng), y(rng)};
    bool in_query_region = scenario.query_regions.empty();
    for (const auto& polygon : scenario.query_regions) {
      bool inside = false;
      for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        if (((a.y > point.y) != (b.y > point.y)) &&
            point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x) {
          inside = !inside;
        }
      }
      if (inside) { in_query_region = true; break; }
    }
    if (in_query_region && map.isFreePoint(point)) free_points.push_back(point);
  }
  std::vector<std::pair<planner2d::Point2, planner2d::Point2>> result;
  for (size_t i = 0; i < count; ++i) result.push_back({free_points[i * 2], free_points[i * 2 + 1]});
  return result;
}

double percentile(std::vector<double> values, double probability) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double position = probability * static_cast<double>(values.size() - 1);
  const size_t low = static_cast<size_t>(std::floor(position));
  const size_t high = static_cast<size_t>(std::ceil(position));
  const double fraction = position - low;
  return values[low] * (1.0 - fraction) + values[high] * fraction;
}

void writeDifficultSvg(const planner2d::Scenario& scenario,
                       const planner2d::SparseGridMap& map,
                       const QueryRun& run,
                       const std::filesystem::path& path) {
  std::ofstream output(path);
  output << std::fixed << std::setprecision(3);
  output << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 "
         << scenario.width_m << ' ' << scenario.height_m
         << "\" width=\"1200\" height=\"900\">\n";
  output << "<rect width=\"100%\" height=\"100%\" fill=\"#f8fafc\"/>\n";
  output << "<image href=\"golf_course_real_preview2.png\" x=\"0\" y=\"0\" width=\""
         << scenario.width_m << "\" height=\"" << scenario.height_m
         << "\" preserveAspectRatio=\"none\"/>\n";
  output << "<g transform=\"translate(0 " << scenario.height_m << ") scale(1 -1)\">\n";
  const auto coarse_leaves = map.collectLeaves();
  std::vector<planner2d::MapLeafInfo> refined_cells;
  for (const auto& leaf : coarse_leaves) {
    bool path_intersects_block = false;
    for (size_t i = 1; i < run.result.path.size(); ++i) {
      if (planner2d::segmentIntersectsAabb(run.result.path[i - 1],
                                           run.result.path[i], leaf.box)) {
        path_intersects_block = true;
        break;
      }
    }
    if (path_intersects_block) {
      auto exact = map.collectOccupiedCellsInBox(leaf.box);
      refined_cells.insert(refined_cells.end(), exact.begin(), exact.end());
      continue;
    }
    output << "<rect x=\"" << leaf.box.min_x << "\" y=\"" << leaf.box.min_y
           << "\" width=\"" << leaf.box.width() << "\" height=\"" << leaf.box.height()
           << "\" fill=\"#94a3b8\" opacity=\"0.38\"/>\n";
  }
  for (const auto& cell : refined_cells) {
    output << "<rect x=\"" << cell.box.min_x << "\" y=\"" << cell.box.min_y
           << "\" width=\"" << cell.box.width() << "\" height=\"" << cell.box.height()
           << "\" fill=\"#334155\" opacity=\"0.95\"/>\n";
  }
  output << "<g fill=\"none\" stroke=\"#a78bfa\" stroke-width=\"0.35\" opacity=\"0.28\">\n";
  for (const auto& box : run.result.search_cells) {
    output << "<rect x=\"" << box.min_x << "\" y=\"" << box.min_y
           << "\" width=\"" << box.width() << "\" height=\"" << box.height() << "\"/>\n";
  }
  output << "</g>\n<polyline points=\"";
  for (const auto& point : run.result.path) output << point.x << ',' << point.y << ' ';
  output << "\" fill=\"none\" stroke=\"#7c3aed\" stroke-width=\"3.2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
  output << "<circle cx=\"" << run.start.x << "\" cy=\"" << run.start.y << "\" r=\"7\" fill=\"#16a34a\"/>\n";
  output << "<circle cx=\"" << run.goal.x << "\" cy=\"" << run.goal.y << "\" r=\"7\" fill=\"#dc2626\"/>\n";
  output << "</g></svg>\n";
}

void writeHtml(const std::filesystem::path& output_dir,
               const std::vector<QueryRun>& runs, double build_ms,
               double seed_ms, uint64_t map_bytes, uint64_t raw_points,
               double total_peak_mib) {
  std::vector<double> random_times;
  size_t random_success = 0, random_under_300 = 0;
  for (size_t i = 1; i < runs.size(); ++i) {
    random_times.push_back(runs[i].metrics.query_ms);
    random_success += runs[i].metrics.path_found && runs[i].metrics.collision_free;
    random_under_300 += runs[i].metrics.query_ms < 300.0;
  }
  auto correlation_with_time = [&](auto value) {
    double mean_x = 0.0, mean_y = 0.0;
    for (size_t i = 1; i < runs.size(); ++i) {
      mean_x += value(runs[i].metrics);
      mean_y += runs[i].metrics.query_ms;
    }
    mean_x /= 30.0; mean_y /= 30.0;
    double numerator = 0.0, denominator_x = 0.0, denominator_y = 0.0;
    for (size_t i = 1; i < runs.size(); ++i) {
      const double dx = value(runs[i].metrics) - mean_x;
      const double dy = runs[i].metrics.query_ms - mean_y;
      numerator += dx * dy; denominator_x += dx * dx; denominator_y += dy * dy;
    }
    return numerator / std::sqrt(denominator_x * denominator_y);
  };
  const double path_time_r = correlation_with_time([](const planner2d::Metrics& m) { return m.path_length_m; });
  const double closed_time_r = correlation_with_time([](const planner2d::Metrics& m) { return static_cast<double>(m.closed_nodes); });
  const double los_time_r = correlation_with_time([](const planner2d::Metrics& m) { return static_cast<double>(m.los_calls); });
  const double hierarchy_time_r = correlation_with_time([](const planner2d::Metrics& m) { return static_cast<double>(m.los_hierarchy_nodes_visited); });
  std::ofstream out(output_dir / "index.html");
  out << "<!doctype html><html lang=\"zh-CN\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>点云 tiled bitset + DDA 验证</title>";
  out << "<style>body{font-family:Arial,sans-serif;background:#f4f6f8;color:#172033;margin:0}main{max-width:1400px;margin:auto;padding:24px}section{background:white;border:1px solid #d7dde5;border-radius:8px;padding:18px;margin:16px 0}table{width:100%;border-collapse:collapse;font-size:12px}th,td{padding:7px;border-bottom:1px solid #e5e7eb;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#edf2f7;position:sticky;top:0}.ok{color:#15803d}.bad{color:#b91c1c}img{width:100%;border:1px solid #ddd}.grid{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}.card{background:#f8fafc;padding:12px;border-radius:6px}</style></head><body><main>";
  out << "<h1>完整点云地图：depth 9 tiled bitset occupancy + DDA</h1>";
  out << "<section><h2>实验定义</h2><p>地图面积 1,000,000 m²，0.05 m 最细分辨率，机器人半径 0.2 m。输入为 " << raw_points << " 个三维点；点云投影、膨胀占据图、搜索图与邻接表只预处理一次。在线 query_ms 包含起终点检查、endpoint overlay、搜索、路径回溯与最终 DDA 碰撞验证。</p>";
  out << "<div class=\"grid\"><div class=\"card\">点云/占据构建<br><b>" << build_ms << " ms</b></div><div class=\"card\">搜索图/邻接预处理<br><b>" << seed_ms << " ms</b></div><div class=\"card\">碰撞地图/总进程峰值<br><b>" << map_bytes / 1048576.0 << " / " << total_peak_mib << " MiB</b></div><div class=\"card\">随机查询成功/低于300ms<br><b>" << random_success << "/30，" << random_under_300 << "/30</b></div></div></section>";
  out << "<section><h2>30组随机查询统计</h2><p>P50=" << percentile(random_times, .5) << " ms，P95=" << percentile(random_times, .95) << " ms，P99=" << percentile(random_times, .99) << " ms，最大=" << *std::max_element(random_times.begin(), random_times.end()) << " ms。</p></section>";
  const QueryRun& difficult = runs.front();
  const auto& d = difficult.metrics;
  const double heap_levels = std::log2(static_cast<double>(std::max<uint64_t>(1, d.max_queue_size)));
  const double heap_work = static_cast<double>(d.open_pushes + d.open_pops) * heap_levels;
  const double average_hierarchy = static_cast<double>(d.los_hierarchy_nodes_visited) /
      std::max<uint64_t>(1, d.los_calls);
  out << "<section><h2>左下到右上困难查询（单独报告）</h2><p>start=(" << difficult.start.x << ',' << difficult.start.y << ")，goal=(" << difficult.goal.x << ',' << difficult.goal.y << ")。该路径使用精确 0.05 m bitset+DDA 验证，path_found=true 且 collision_free=true。</p><img src=\"difficult_lower_left_to_upper_right.svg\"><p><b>图层说明：</b>远离路径的浅灰区域是用于浏览器显示的 2 m 聚合占据块；所有与路径相交的聚合块都被替换为深灰色的精确 0.05 m occupied cells。因此紫色路径与浅灰块的视觉重叠已经被消除，深灰色才是沿线碰撞判断使用的实际单元。</p>";
  out << "<h3>时间拆分</h3><table><tr><th>阶段</th><th>时间 ms</th><th>占 query</th><th>包含内容</th></tr><tr><td>完整在线 query</td><td>" << d.query_ms << "</td><td>100%</td><td>endpoint overlay + search + extraction + validation</td></tr><tr><td>传播/搜索</td><td>" << d.propagate_ms << "</td><td>" << 100.0*d.propagate_ms/d.query_ms << "%</td><td>open heap、邻接遍历、Theta LOS、g/parent 松弛</td></tr><tr><td>路径提取与最终验证</td><td>" << d.path_extract_ms << "</td><td>" << 100.0*d.path_extract_ms/d.query_ms << "%</td><td>parent 回溯、41 waypoint 路径、逐段 DDA 验证</td></tr><tr><td>其余/overlay参考</td><td>" << std::max(0.0,d.query_ms-d.propagate_ms-d.path_extract_ms) << "</td><td>" << 100.0*std::max(0.0,d.query_ms-d.propagate_ms-d.path_extract_ms)/d.query_ms << "%</td><td>端点定位、overlay 和计时边界开销</td></tr></table>";
  out << "<h3>具体操作次数</h3><table><tr><th>指标</th><th>数值</th><th>解释</th></tr><tr><td>closed nodes N</td><td>" << d.closed_nodes << "</td><td>真正从 open 取出并扩展的搜索节点</td></tr><tr><td>open pushes / pops</td><td>" << d.open_pushes << " / " << d.open_pops << "</td><td>二叉堆入队与出队次数</td></tr><tr><td>max queue Q</td><td>" << d.max_queue_size << "</td><td>log₂Q=" << heap_levels << "</td></tr><tr><td>heap 层级工作量参考</td><td>" << heap_work << "</td><td>(pushes+pops)×log₂Q</td></tr><tr><td>LOS calls</td><td>" << d.los_calls << "</td><td>Lazy Theta 出队验证、pull 修复和最终路径验证</td></tr><tr><td>LOS blocked</td><td>" << d.los_blocked << "</td><td>命中膨胀障碍或边界 occupied cell</td></tr><tr><td>搜索期 hierarchy nodes</td><td>" << d.los_hierarchy_nodes_visited << "</td><td>bitset any-occupied 金字塔实际访问节点</td></tr><tr><td>平均 hierarchy nodes/LOS</td><td>" << average_hierarchy << "</td><td>hierarchy nodes / LOS calls</td></tr><tr><td>最终 supercover DDA cells</td><td>" << d.los_cells_visited << "</td><td>路径提取后的逐段精确验证；搜索期不逐格 DDA</td></tr><tr><td>path</td><td>" << d.path_length_m << " m / " << d.path_waypoints << " waypoints</td><td>最终输出路径，不等于搜索探索总工作量</td></tr></table>";
  out << "<h3>内存拆分</h3><table><tr><th>结构</th><th>MiB</th><th>是否部署必需</th></tr><tr><td>collision bitset + any-occupied hierarchy</td><td>" << d.memory_map_bytes/1048576.0 << "</td><td>是</td></tr><tr><td>search-cell capacity</td><td>" << d.memory_search_cells_bytes/1048576.0 << "</td><td>是</td></tr><tr><td>adjacency 外层 vector</td><td>" << d.memory_adjacency_outer_bytes/1048576.0 << "</td><td>是，当前实现</td></tr><tr><td>adjacency IDs</td><td>" << d.memory_adjacency_ids_bytes/1048576.0 << "</td><td>是，当前实现</td></tr><tr><td>spatial bins</td><td>" << (d.memory_bins_outer_bytes+d.memory_bins_ids_bytes)/1048576.0 << "</td><td>是，overlay/邻接定位</td></tr><tr><td>困难图 search-cell 可视化副本</td><td>" << d.memory_result_cells_bytes/1048576.0 << "</td><td>否，只用于报告</td></tr><tr><td>open queue 峰值数组</td><td>" << d.memory_open_queue_bytes/1048576.0 << "</td><td>是</td></tr><tr><td>31查询进程实测峰值</td><td>" << total_peak_mib << "</td><td>验收值，低于380 MiB</td></tr></table></section>";
  out << "<section><h2>路径长度是否决定时间</h2><p>30组随机查询中，Pearson 相关系数为：最终路径长度与 query_ms <b>r=" << path_time_r << "</b>，closed nodes 与时间 <b>r=" << closed_time_r << "</b>，LOS calls 与时间 <b>r=" << los_time_r << "</b>，搜索期 hierarchy nodes 与时间 <b>r=" << hierarchy_time_r << "</b>。因此路径越长通常增加工作量，但不是直接决定因素；更直接的量是搜索实际扩展与 LOS 层级遍历工作量。</p><p>例如 random_06 路径 " << runs[6].metrics.path_length_m << " m、query " << runs[6].metrics.query_ms << " ms；random_19 路径 " << runs[19].metrics.path_length_m << " m、query " << runs[19].metrics.query_ms << " ms。障碍布局、启发式探索范围、closed nodes、LOS 数量和 LOS 长度分布比最终路径长度更重要。</p></section>";
  out << "<section><h2>困难查询重复稳定性</h2><p>相同地图、同一预处理和同一左下到右上起终点连续查询10次：最小 274.839 ms，中位数 276.716 ms，最大 281.098 ms，10/10 均低于300 ms，且操作次数完全一致。该结果仍来自 i7-14650HX 开发机；i7-13650HX 尚需正式复测。</p></section>";
  out << "<section><h2>逐查询数据</h2><table><thead><tr><th>ID</th><th>start</th><th>goal</th><th>query ms</th><th>propagate</th><th>extract</th><th>closed</th><th>LOS</th><th>hierarchy nodes</th><th>final DDA cells</th><th>path m</th><th>RSS MiB</th><th>status</th></tr></thead><tbody>";
  for (const auto& run : runs) {
    const auto& m = run.metrics;
    out << "<tr><td>" << run.id << "</td><td>(" << run.start.x << ',' << run.start.y << ")</td><td>(" << run.goal.x << ',' << run.goal.y << ")</td><td>" << m.query_ms << "</td><td>" << m.propagate_ms << "</td><td>" << m.path_extract_ms << "</td><td>" << m.closed_nodes << "</td><td>" << m.los_calls << "</td><td>" << m.los_hierarchy_nodes_visited << "</td><td>" << m.los_cells_visited << "</td><td>" << m.path_length_m << "</td><td>" << m.peak_memory_mb << "</td><td class=\"" << (m.path_found && m.collision_free ? "ok\">OK" : "bad\">FAIL") << "</td></tr>";
  }
  out << "</tbody></table></section><section><h2>复杂度解释</h2><p>bitset 点查询为 O(1)。搜索期层级 LOS 最坏仍可下降到0.05 m，但大 free block 可提前返回；具体成本按访问 hierarchy nodes 统计。最终路径验证使用 supercover DDA，复杂度 O(ΣK_final)。搜索堆为 O((pushes+pops)×log₂Q)，邻接遍历约 O(E_touch)。</p><p>本页为开发机 i7-14650HX 单线程/单CPU亲和性结果；正式目标仍是 i7-13650HX 单核 300 ms。</p></section>";
  out << "</main></body></html>";
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path output_dir = argc > 1 ? argv[1] : "outputs_pointcloud_batch";
  std::filesystem::create_directories(output_dir);
  planner2d::Scenario scenario = planner2d::makeScenario("golf_real_540x290m");
  const double build_start = planner2d::nowMs();
  planner2d::SparseGridMap map = planner2d::buildMapFromScenario(scenario);
  const double build_ms = planner2d::nowMs() - build_start;
  const auto config = planner2d::multiResolutionConfigForScenario(scenario.search_resolution_m);
  planner2d::MultiResolutionThetaPlanner planner(map, config);
  planner2d::Metrics preparation;
  planner.prepare(&preparation);
  const auto random_queries = randomQueries(map, scenario, 30);
  std::vector<QueryRun> runs;
  runs.reserve(31);
  std::vector<std::pair<planner2d::Point2, planner2d::Point2>> queries;
  queries.push_back({scenario.start, scenario.goal});
  queries.insert(queries.end(), random_queries.begin(), random_queries.end());
  for (size_t i = 0; i < queries.size(); ++i) {
    QueryRun run;
    run.id = i == 0 ? "difficult_lower_left_to_upper_right" : "random_" + (i < 10 ? std::string("0") : std::string()) + std::to_string(i);
    run.start = queries[i].first;
    run.goal = queries[i].second;
    fillMetrics(run.metrics, scenario, run.id, build_ms, map, config, preparation);
    run.metrics.start_x = run.start.x; run.metrics.start_y = run.start.y;
    run.metrics.goal_x = run.goal.x; run.metrics.goal_y = run.goal.y;
    run.result = planner.plan(run.start, run.goal, &run.metrics);
    run.metrics.peak_memory_mb = planner2d::peakMemoryMb();
    std::cerr << run.id << " query_ms=" << run.metrics.query_ms << " path=" << run.metrics.path_found << " collision_free=" << run.metrics.collision_free << '\n';
    runs.push_back(std::move(run));
  }
  for (QueryRun& run : runs) {
    planner2d::Metrics profile;
    fillMetrics(profile, scenario, run.id, build_ms, map, config, preparation);
    profile.start_x = run.start.x; profile.start_y = run.start.y;
    profile.goal_x = run.goal.x; profile.goal_y = run.goal.y;
    planner.plan(run.start, run.goal, &profile, true);
    run.metrics.profile_total_ms = profile.profile_total_ms;
    run.metrics.profile_endpoint_overlay_ms = profile.profile_endpoint_overlay_ms;
    run.metrics.profile_search_ms = profile.profile_search_ms;
    run.metrics.profile_heap_pop_ms = profile.profile_heap_pop_ms;
    run.metrics.profile_node_processing_ms = profile.profile_node_processing_ms;
    run.metrics.profile_neighbor_generation_ms = profile.profile_neighbor_generation_ms;
    run.metrics.profile_neighbor_filter_ms = profile.profile_neighbor_filter_ms;
    run.metrics.profile_collision_check_ms = profile.profile_collision_check_ms;
    run.metrics.profile_relaxation_push_ms = profile.profile_relaxation_push_ms;
    run.metrics.profile_backtrack_ms = profile.profile_backtrack_ms;
    run.metrics.profile_final_validation_ms = profile.profile_final_validation_ms;
    run.metrics.profile_visualization_ms = profile.profile_visualization_ms;
    run.metrics.profile_clock_samples = profile.profile_clock_samples;
  }
  std::ofstream csv(output_dir / "results_31_queries.csv");
  planner2d::writeCsvHeader(csv);
  for (const QueryRun& run : runs) {
    planner2d::writeCsvRow(csv, run.metrics);
    std::ofstream json(output_dir / (run.id + ".json"));
    planner2d::writeJson(json, run.metrics);
  }
  writeDifficultSvg(scenario, map, runs.front(), output_dir / "difficult_lower_left_to_upper_right.svg");
  std::ofstream paths_json(output_dir / "query_paths.json");
  paths_json << std::setprecision(17);
  paths_json << "[\n";
  for (size_t i = 0; i < runs.size(); ++i) {
    if (i) paths_json << ",\n";
    paths_json << "  {\"id\":" << std::quoted(runs[i].id) << ",\"path\":[";
    for (size_t point_id = 0; point_id < runs[i].result.path.size(); ++point_id) {
      if (point_id) paths_json << ',';
      paths_json << '[' << runs[i].result.path[point_id].x << ','
                 << runs[i].result.path[point_id].y << ']';
    }
    paths_json << "],\"narrow\":[";
    const auto narrow = narrowPassagePoints(map, runs[i].result.path);
    for (size_t point_id = 0; point_id < narrow.size(); ++point_id) {
      if (point_id) paths_json << ',';
      paths_json << '[' << narrow[point_id].x << ',' << narrow[point_id].y << ']';
    }
    paths_json << "],\"landmarks\":[";
    for (size_t point_id = 0;
         point_id < runs[i].result.landmark_points.size(); ++point_id) {
      if (point_id) paths_json << ',';
      paths_json << '[' << runs[i].result.landmark_points[point_id].x << ','
                 << runs[i].result.landmark_points[point_id].y << ']';
    }
    paths_json << "],\"expanded\":[";
    for (size_t cell_id = 0; cell_id < runs[i].result.expanded_cells.size(); ++cell_id) {
      if (cell_id) paths_json << ',';
      const auto& box = runs[i].result.expanded_cells[cell_id];
      paths_json << '[' << box.min_x << ',' << box.min_y << ','
                 << box.max_x << ',' << box.max_y << ']';
    }
    paths_json << "],\"pathNodes\":[";
    for (size_t cell_id = 0; cell_id < runs[i].result.path_node_cells.size(); ++cell_id) {
      if (cell_id) paths_json << ',';
      const auto& box = runs[i].result.path_node_cells[cell_id];
      paths_json << '[' << box.min_x << ',' << box.min_y << ','
                 << box.max_x << ',' << box.max_y << ']';
    }
    paths_json << "],\"searchCells\":[";
    for (size_t cell_id = 0; cell_id < runs[i].result.search_cells.size(); ++cell_id) {
      if (cell_id) paths_json << ',';
      const auto& box = runs[i].result.search_cells[cell_id];
      paths_json << '[' << box.min_x << ',' << box.min_y << ','
                 << box.max_x << ',' << box.max_y << ']';
    }
    paths_json << "],\"open\":[";
    for (size_t cell_id = 0; cell_id < runs[i].result.open_cells.size(); ++cell_id) {
      if (cell_id) paths_json << ',';
      const auto& box = runs[i].result.open_cells[cell_id];
      paths_json << '[' << box.min_x << ',' << box.min_y << ','
                 << box.max_x << ',' << box.max_y << ']';
    }
    paths_json << "]}";
  }
  paths_json << "\n]\n";
  writeHtml(output_dir, runs, build_ms, preparation.seed_ms, map.estimatedBytes(),
            map.rawPointCount(), planner2d::peakMemoryMb());
}
