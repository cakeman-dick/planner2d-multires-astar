#pragma once

#include <cstdint>
#include <iosfwd>
#include <string>

namespace planner2d {

struct Metrics {
  std::string scenario;
  std::string scenario_name;
  std::string planner_name;
  std::string search_representation;
  std::string refine_count_type;
  double area_m2 = 0.0;
  double width_m = 0.0;
  double height_m = 0.0;
  double min_cell_width_m = 0.05;
  double robot_radius_m = 0.0;
  double search_resolution_m = 0.0;
  double min_search_resolution_m = 0.0;
  double max_search_cell_width_m = 0.0;
  double obstacle_refine_resolution_m = 0.0;
  double start_x = 0.0;
  double start_y = 0.0;
  double goal_x = 0.0;
  double goal_y = 0.0;

  double build_ms = 0.0;
  double query_ms = 0.0;
  double query_cpu_ms = 0.0;
  double query_cpu_utilization_percent = 0.0;
  double seed_ms = 0.0;
  double edge_cache_build_ms = 0.0;
  double overlay_adjacency_build_ms = 0.0;
  double propagate_ms = 0.0;
  double path_extract_ms = 0.0;
  double visualization_extract_ms = 0.0;
  double profile_total_ms = 0.0;
  double profile_endpoint_overlay_ms = 0.0;
  double profile_search_ms = 0.0;
  double profile_heap_pop_ms = 0.0;
  double profile_node_processing_ms = 0.0;
  double profile_neighbor_generation_ms = 0.0;
  double profile_neighbor_filter_ms = 0.0;
  double profile_collision_check_ms = 0.0;
  double profile_relaxation_push_ms = 0.0;
  double profile_backtrack_ms = 0.0;
  double profile_final_validation_ms = 0.0;
  double profile_visualization_ms = 0.0;
  double planning_peak_memory_mb = 0.0;
  double peak_memory_mb = 0.0;
  std::string cpu_model;
  uint32_t logical_cpus = 0;
  uint32_t affinity_cpus = 0;
  int32_t start_cpu = -1;
  int32_t end_cpu = -1;

  uint64_t map_nodes = 0;
  uint64_t search_nodes = 0;
  uint64_t open_pushes = 0;
  uint64_t open_pops = 0;
  uint64_t max_queue_size = 0;
  uint64_t closed_nodes = 0;
  uint64_t visualization_closed_nodes = 0;
  uint64_t visualization_open_nodes = 0;
  uint64_t refine_count = 0;
  uint64_t los_calls = 0;
  uint64_t los_cells_visited = 0;
  uint64_t los_hierarchy_nodes_visited = 0;
  uint64_t los_blocked = 0;
  uint64_t los_cache_hits = 0;
  uint64_t edge_cache_hits = 0;
  uint64_t online_edge_dda_checks = 0;
  uint64_t edge_cache_entries = 0;
  uint64_t edge_cache_free = 0;
  uint64_t edge_cache_blocked = 0;
  uint64_t memory_edge_cache_bytes = 0;
  uint64_t memory_edge_cache_outer_bytes = 0;
  uint64_t memory_edge_cache_state_bytes = 0;
  uint64_t overlay_temp_nodes = 0;
  uint64_t overlay_adjacency_entries = 0;
  uint64_t overlay_build_geometric_tests = 0;
  uint64_t overlay_query_scan_tests_avoided = 0;
  uint64_t memory_overlay_adjacency_bytes = 0;

  uint64_t memory_map_bytes = 0;
  uint64_t memory_search_cells_bytes = 0;
  uint64_t memory_adjacency_outer_bytes = 0;
  uint64_t memory_adjacency_ids_bytes = 0;
  uint64_t memory_bins_outer_bytes = 0;
  uint64_t memory_bins_ids_bytes = 0;
  uint64_t memory_result_cells_bytes = 0;
  uint64_t memory_open_queue_bytes = 0;
  uint64_t adjacency_edges = 0;
  uint64_t adjacency_capacity = 0;
  uint64_t bin_count = 0;
  uint64_t bin_entries = 0;
  uint64_t bin_capacity = 0;
  uint64_t search_cell_capacity = 0;
  uint64_t adjacency_candidate_checks = 0;
  uint64_t profile_clock_samples = 0;

  bool path_found = false;
  bool collision_free = false;
  double path_length_m = 0.0;
  uint64_t path_waypoints = 0;
};

double nowMs();
double processCpuMs();
double peakMemoryMb();
std::string cpuModelName();
uint32_t logicalCpuCount();
uint32_t affinityCpuCount();
int32_t currentCpu();
void writeJson(std::ostream& os, const Metrics& metrics);
void writeCsvHeader(std::ostream& os);
void writeCsvRow(std::ostream& os, const Metrics& metrics);

}  // namespace planner2d
