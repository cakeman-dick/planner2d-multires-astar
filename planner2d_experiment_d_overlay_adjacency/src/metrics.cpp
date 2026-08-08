#include "planner2d/metrics.hpp"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <string>
#include <thread>
#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#else
#include <unistd.h>
#include <sched.h>
#include <sys/resource.h>
#endif

namespace planner2d {

double nowMs() {
  using Clock = std::chrono::steady_clock;
  const auto now = Clock::now().time_since_epoch();
  return std::chrono::duration<double, std::milli>(now).count();
}

double processCpuMs() {
#if defined(_WIN32)
  FILETIME creation{}, exit{}, kernel{}, user{};
  if (!GetProcessTimes(GetCurrentProcess(), &creation, &exit, &kernel, &user)) return 0.0;
  ULARGE_INTEGER k{}, u{};
  k.LowPart = kernel.dwLowDateTime; k.HighPart = kernel.dwHighDateTime;
  u.LowPart = user.dwLowDateTime; u.HighPart = user.dwHighDateTime;
  return static_cast<double>(k.QuadPart + u.QuadPart) / 10000.0;
#else
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) {
    return 0.0;
  }
  const double user_ms = static_cast<double>(usage.ru_utime.tv_sec) * 1000.0 +
                         static_cast<double>(usage.ru_utime.tv_usec) / 1000.0;
  const double sys_ms = static_cast<double>(usage.ru_stime.tv_sec) * 1000.0 +
                        static_cast<double>(usage.ru_stime.tv_usec) / 1000.0;
  return user_ms + sys_ms;
#endif
}

double peakMemoryMb() {
#if defined(_WIN32)
  PROCESS_MEMORY_COUNTERS counters{};
  if (!GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters))) return 0.0;
  return static_cast<double>(counters.PeakWorkingSetSize) / (1024.0 * 1024.0);
#else
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) {
    return 0.0;
  }
#if defined(__APPLE__)
  return static_cast<double>(usage.ru_maxrss) / (1024.0 * 1024.0);
#else
  return static_cast<double>(usage.ru_maxrss) / 1024.0;
#endif
#endif
}

std::string cpuModelName() {
#if defined(_WIN32)
  return "Windows development CPU (see host specification)";
#else
  std::ifstream cpuinfo("/proc/cpuinfo");
  std::string line;
  while (std::getline(cpuinfo, line)) {
    const std::string key = "model name";
    if (line.rfind(key, 0) == 0) {
      const size_t colon = line.find(':');
      if (colon != std::string::npos) {
        size_t start = colon + 1;
        while (start < line.size() && line[start] == ' ') {
          ++start;
        }
        return line.substr(start);
      }
    }
  }
  return "unknown";
#endif
}

uint32_t logicalCpuCount() {
  return std::thread::hardware_concurrency();
}

uint32_t affinityCpuCount() {
#if defined(_WIN32)
  DWORD_PTR process_mask = 0, system_mask = 0;
  if (!GetProcessAffinityMask(GetCurrentProcess(), &process_mask, &system_mask)) return 0;
  uint32_t count = 0;
  while (process_mask) { count += static_cast<uint32_t>(process_mask & 1U); process_mask >>= 1U; }
  return count;
#elif defined(__linux__)
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) != 0) {
    return 0;
  }
  return static_cast<uint32_t>(CPU_COUNT(&set));
#else
  return 0;
#endif
}

int32_t currentCpu() {
#if defined(_WIN32)
  return static_cast<int32_t>(GetCurrentProcessorNumber());
#elif defined(__linux__)
  return sched_getcpu();
#else
  return -1;
#endif
}

void writeJson(std::ostream& os, const Metrics& m) {
  os << std::fixed << std::setprecision(3);
  os << "{\n";
  os << "  \"scenario\": \"" << m.scenario << "\",\n";
  os << "  \"scenario_name\": \"" << m.scenario_name << "\",\n";
  os << "  \"planner_name\": \"" << m.planner_name << "\",\n";
  os << "  \"search_representation\": \"" << m.search_representation << "\",\n";
  os << "  \"refine_count_type\": \"" << m.refine_count_type << "\",\n";
  os << "  \"area_m2\": " << m.area_m2 << ",\n";
  os << "  \"width_m\": " << m.width_m << ",\n";
  os << "  \"height_m\": " << m.height_m << ",\n";
  os << "  \"min_cell_width_m\": " << m.min_cell_width_m << ",\n";
  os << "  \"robot_radius_m\": " << m.robot_radius_m << ",\n";
  os << "  \"search_resolution_m\": " << m.search_resolution_m << ",\n";
  os << "  \"min_search_resolution_m\": " << m.min_search_resolution_m << ",\n";
  os << "  \"max_search_cell_width_m\": " << m.max_search_cell_width_m << ",\n";
  os << "  \"obstacle_refine_resolution_m\": "
     << m.obstacle_refine_resolution_m << ",\n";
  os << "  \"start_x\": " << m.start_x << ",\n";
  os << "  \"start_y\": " << m.start_y << ",\n";
  os << "  \"goal_x\": " << m.goal_x << ",\n";
  os << "  \"goal_y\": " << m.goal_y << ",\n";
  os << "  \"build_ms\": " << m.build_ms << ",\n";
  os << "  \"query_ms\": " << m.query_ms << ",\n";
  os << "  \"query_cpu_ms\": " << m.query_cpu_ms << ",\n";
  os << "  \"query_cpu_utilization_percent\": "
     << m.query_cpu_utilization_percent << ",\n";
  os << "  \"seed_ms\": " << m.seed_ms << ",\n";
  os << "  \"edge_cache_build_ms\": " << m.edge_cache_build_ms << ",\n";
  os << "  \"overlay_adjacency_build_ms\": "
     << m.overlay_adjacency_build_ms << ",\n";
  os << "  \"propagate_ms\": " << m.propagate_ms << ",\n";
  os << "  \"path_extract_ms\": " << m.path_extract_ms << ",\n";
  os << "  \"visualization_extract_ms\": " << m.visualization_extract_ms << ",\n";
  os << "  \"profile_total_ms\": " << m.profile_total_ms << ",\n";
  os << "  \"profile_endpoint_overlay_ms\": " << m.profile_endpoint_overlay_ms << ",\n";
  os << "  \"profile_search_ms\": " << m.profile_search_ms << ",\n";
  os << "  \"profile_heap_pop_ms\": " << m.profile_heap_pop_ms << ",\n";
  os << "  \"profile_node_processing_ms\": " << m.profile_node_processing_ms << ",\n";
  os << "  \"profile_neighbor_generation_ms\": " << m.profile_neighbor_generation_ms << ",\n";
  os << "  \"profile_neighbor_filter_ms\": " << m.profile_neighbor_filter_ms << ",\n";
  os << "  \"profile_collision_check_ms\": " << m.profile_collision_check_ms << ",\n";
  os << "  \"profile_relaxation_push_ms\": " << m.profile_relaxation_push_ms << ",\n";
  os << "  \"profile_backtrack_ms\": " << m.profile_backtrack_ms << ",\n";
  os << "  \"profile_final_validation_ms\": " << m.profile_final_validation_ms << ",\n";
  os << "  \"profile_visualization_ms\": " << m.profile_visualization_ms << ",\n";
  os << "  \"planning_peak_memory_mb\": " << m.planning_peak_memory_mb << ",\n";
  os << "  \"peak_memory_mb\": " << m.peak_memory_mb << ",\n";
  os << "  \"map_nodes\": " << m.map_nodes << ",\n";
  os << "  \"search_nodes\": " << m.search_nodes << ",\n";
  os << "  \"open_pushes\": " << m.open_pushes << ",\n";
  os << "  \"open_pops\": " << m.open_pops << ",\n";
  os << "  \"max_queue_size\": " << m.max_queue_size << ",\n";
  os << "  \"closed_nodes\": " << m.closed_nodes << ",\n";
  os << "  \"visualization_closed_nodes\": " << m.visualization_closed_nodes << ",\n";
  os << "  \"visualization_open_nodes\": " << m.visualization_open_nodes << ",\n";
  os << "  \"refine_count\": " << m.refine_count << ",\n";
  os << "  \"los_calls\": " << m.los_calls << ",\n";
  os << "  \"los_cells_visited\": " << m.los_cells_visited << ",\n";
  os << "  \"los_hierarchy_nodes_visited\": "
     << m.los_hierarchy_nodes_visited << ",\n";
  os << "  \"los_blocked\": " << m.los_blocked << ",\n";
  os << "  \"los_cache_hits\": " << m.los_cache_hits << ",\n";
  os << "  \"edge_cache_hits\": " << m.edge_cache_hits << ",\n";
  os << "  \"online_edge_dda_checks\": " << m.online_edge_dda_checks << ",\n";
  os << "  \"edge_cache_entries\": " << m.edge_cache_entries << ",\n";
  os << "  \"edge_cache_free\": " << m.edge_cache_free << ",\n";
  os << "  \"edge_cache_blocked\": " << m.edge_cache_blocked << ",\n";
  os << "  \"memory_edge_cache_bytes\": " << m.memory_edge_cache_bytes << ",\n";
  os << "  \"memory_edge_cache_outer_bytes\": "
     << m.memory_edge_cache_outer_bytes << ",\n";
  os << "  \"memory_edge_cache_state_bytes\": "
     << m.memory_edge_cache_state_bytes << ",\n";
  os << "  \"overlay_temp_nodes\": " << m.overlay_temp_nodes << ",\n";
  os << "  \"overlay_adjacency_entries\": "
     << m.overlay_adjacency_entries << ",\n";
  os << "  \"overlay_build_geometric_tests\": "
     << m.overlay_build_geometric_tests << ",\n";
  os << "  \"overlay_query_scan_tests_avoided\": "
     << m.overlay_query_scan_tests_avoided << ",\n";
  os << "  \"memory_overlay_adjacency_bytes\": "
     << m.memory_overlay_adjacency_bytes << ",\n";
  os << "  \"memory_map_bytes\": " << m.memory_map_bytes << ",\n";
  os << "  \"memory_search_cells_bytes\": " << m.memory_search_cells_bytes << ",\n";
  os << "  \"memory_adjacency_outer_bytes\": " << m.memory_adjacency_outer_bytes << ",\n";
  os << "  \"memory_adjacency_ids_bytes\": " << m.memory_adjacency_ids_bytes << ",\n";
  os << "  \"memory_bins_outer_bytes\": " << m.memory_bins_outer_bytes << ",\n";
  os << "  \"memory_bins_ids_bytes\": " << m.memory_bins_ids_bytes << ",\n";
  os << "  \"memory_result_cells_bytes\": " << m.memory_result_cells_bytes << ",\n";
  os << "  \"memory_open_queue_bytes\": " << m.memory_open_queue_bytes << ",\n";
  os << "  \"adjacency_edges\": " << m.adjacency_edges << ",\n";
  os << "  \"adjacency_capacity\": " << m.adjacency_capacity << ",\n";
  os << "  \"bin_count\": " << m.bin_count << ",\n";
  os << "  \"bin_entries\": " << m.bin_entries << ",\n";
  os << "  \"bin_capacity\": " << m.bin_capacity << ",\n";
  os << "  \"search_cell_capacity\": " << m.search_cell_capacity << ",\n";
  os << "  \"adjacency_candidate_checks\": " << m.adjacency_candidate_checks << ",\n";
  os << "  \"profile_clock_samples\": " << m.profile_clock_samples << ",\n";
  os << "  \"path_found\": " << (m.path_found ? "true" : "false") << ",\n";
  os << "  \"collision_free\": " << (m.collision_free ? "true" : "false") << ",\n";
  os << "  \"path_length_m\": " << m.path_length_m << ",\n";
  os << "  \"path_waypoints\": " << m.path_waypoints << ",\n";
  os << "  \"cpu_model\": \"" << m.cpu_model << "\",\n";
  os << "  \"logical_cpus\": " << m.logical_cpus << ",\n";
  os << "  \"affinity_cpus\": " << m.affinity_cpus << ",\n";
  os << "  \"start_cpu\": " << m.start_cpu << ",\n";
  os << "  \"end_cpu\": " << m.end_cpu << "\n";
  os << "}\n";
}

void writeCsvHeader(std::ostream& os) {
  os << "planner_name,scenario_name,scenario,search_representation,area_m2,"
        "refine_count_type,"
        "width_m,height_m,min_cell_width_m,robot_radius_m,search_resolution_m,"
        "min_search_resolution_m,"
        "max_search_cell_width_m,obstacle_refine_resolution_m,start_x,start_y,"
        "goal_x,goal_y,build_ms,query_ms,"
        "query_cpu_ms,query_cpu_utilization_percent,"
        "seed_ms,edge_cache_build_ms,overlay_adjacency_build_ms,propagate_ms,path_extract_ms,visualization_extract_ms,"
        "profile_total_ms,profile_endpoint_overlay_ms,profile_search_ms,profile_heap_pop_ms,"
        "profile_node_processing_ms,profile_neighbor_generation_ms,profile_neighbor_filter_ms,"
        "profile_collision_check_ms,profile_relaxation_push_ms,profile_backtrack_ms,"
        "profile_final_validation_ms,profile_visualization_ms,"
        "planning_peak_memory_mb,peak_memory_mb,map_nodes,"
        "search_nodes,open_pushes,open_pops,max_queue_size,closed_nodes,visualization_closed_nodes,visualization_open_nodes,"
        "refine_count,los_calls,los_cells_visited,los_hierarchy_nodes_visited,los_blocked,"
        "edge_cache_hits,online_edge_dda_checks,edge_cache_entries,edge_cache_free,"
        "edge_cache_blocked,memory_edge_cache_bytes,memory_edge_cache_outer_bytes,"
        "memory_edge_cache_state_bytes,overlay_temp_nodes,overlay_adjacency_entries,"
        "overlay_build_geometric_tests,overlay_query_scan_tests_avoided,"
        "memory_overlay_adjacency_bytes,path_found,"
        "collision_free,path_length_m,path_waypoints,memory_map_bytes,"
        "memory_search_cells_bytes,memory_adjacency_outer_bytes,"
        "memory_adjacency_ids_bytes,memory_bins_outer_bytes,memory_bins_ids_bytes,"
        "memory_result_cells_bytes,memory_open_queue_bytes,adjacency_edges,"
        "adjacency_capacity,bin_count,bin_entries,bin_capacity,search_cell_capacity,"
        "adjacency_candidate_checks,profile_clock_samples,"
        "cpu_model,logical_cpus,affinity_cpus,start_cpu,end_cpu\n";
}

void writeCsvRow(std::ostream& os, const Metrics& m) {
  os << std::fixed << std::setprecision(3);
  os << m.planner_name << ',' << m.scenario_name << ',' << m.scenario << ','
     << m.search_representation << ',' << m.area_m2 << ','
     << m.refine_count_type << ','
     << m.width_m << ',' << m.height_m << ',' << m.min_cell_width_m << ','
     << m.robot_radius_m << ',' << m.search_resolution_m << ','
     << m.min_search_resolution_m << ',' << m.max_search_cell_width_m << ','
     << m.obstacle_refine_resolution_m << ',' << m.start_x << ','
     << m.start_y << ',' << m.goal_x << ',' << m.goal_y << ','
     << m.build_ms << ',' << m.query_ms << ','
     << m.query_cpu_ms << ',' << m.query_cpu_utilization_percent << ','
     << m.seed_ms << ',' << m.edge_cache_build_ms << ','
     << m.overlay_adjacency_build_ms << ',' << m.propagate_ms << ','
     << m.path_extract_ms << ','
     << m.visualization_extract_ms << ','
     << m.profile_total_ms << ',' << m.profile_endpoint_overlay_ms << ','
     << m.profile_search_ms << ',' << m.profile_heap_pop_ms << ','
     << m.profile_node_processing_ms << ',' << m.profile_neighbor_generation_ms << ','
     << m.profile_neighbor_filter_ms << ',' << m.profile_collision_check_ms << ','
     << m.profile_relaxation_push_ms << ',' << m.profile_backtrack_ms << ','
     << m.profile_final_validation_ms << ',' << m.profile_visualization_ms << ','
     << m.planning_peak_memory_mb << ','
     << m.peak_memory_mb << ',' << m.map_nodes << ',' << m.search_nodes << ','
     << m.open_pushes << ',' << m.open_pops << ',' << m.max_queue_size << ','
     << m.closed_nodes << ',' << m.visualization_closed_nodes << ','
     << m.visualization_open_nodes << ',' << m.refine_count << ',' << m.los_calls << ','
     << m.los_cells_visited << ',' << m.los_hierarchy_nodes_visited << ','
     << m.los_blocked << ',' << m.edge_cache_hits << ','
     << m.online_edge_dda_checks << ',' << m.edge_cache_entries << ','
     << m.edge_cache_free << ',' << m.edge_cache_blocked << ','
     << m.memory_edge_cache_bytes << ','
     << m.memory_edge_cache_outer_bytes << ','
     << m.memory_edge_cache_state_bytes << ',' << m.overlay_temp_nodes << ','
     << m.overlay_adjacency_entries << ','
     << m.overlay_build_geometric_tests << ','
     << m.overlay_query_scan_tests_avoided << ','
     << m.memory_overlay_adjacency_bytes << ','
     << (m.path_found ? 1 : 0) << ',' << (m.collision_free ? 1 : 0) << ','
     << m.path_length_m << ',' << m.path_waypoints << ','
     << m.memory_map_bytes << ',' << m.memory_search_cells_bytes << ','
     << m.memory_adjacency_outer_bytes << ',' << m.memory_adjacency_ids_bytes << ','
     << m.memory_bins_outer_bytes << ',' << m.memory_bins_ids_bytes << ','
     << m.memory_result_cells_bytes << ',' << m.memory_open_queue_bytes << ','
     << m.adjacency_edges << ',' << m.adjacency_capacity << ','
     << m.bin_count << ',' << m.bin_entries << ',' << m.bin_capacity << ','
     << m.search_cell_capacity << ',' << m.adjacency_candidate_checks << ','
     << m.profile_clock_samples << ",\"" << m.cpu_model
     << "\"," << m.logical_cpus << ',' << m.affinity_cpus << ','
     << m.start_cpu << ',' << m.end_cpu << '\n';
}

}  // namespace planner2d
