#include "planner2d/multi_resolution_theta.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>
#include <unordered_set>

namespace planner2d {

namespace {

double nextPowerOfTwoMultiple(double value, double min_width) {
  double width = min_width;
  while (width + 1e-12 < value) {
    width *= 2.0;
  }
  return width;
}

}  // namespace

MultiResolutionThetaPlanner::MultiResolutionThetaPlanner(
    const SparseGridMap& map, MultiResolutionThetaConfig config)
    : map_(map), los_(map), config_(config) {
  config_.min_search_resolution_m =
      std::max(config_.min_search_resolution_m, map_.minCellWidth());
  config_.obstacle_refine_resolution_m =
      std::max(config_.obstacle_refine_resolution_m,
               config_.min_search_resolution_m);
  config_.max_search_cell_width_m = std::max(
      config_.max_search_cell_width_m, config_.min_search_resolution_m);
}

void MultiResolutionThetaPlanner::prepare(Metrics* metrics) {
  if (prepared_) {
    return;
  }
  const double prepare_start = nowMs();
  prepareBaseSearchCells(metrics);
  prepared_ = true;
  if (metrics) {
    metrics->seed_ms = nowMs() - prepare_start;
    metrics->search_nodes = base_cell_count_;
  }
}

void MultiResolutionThetaPlanner::recordMemoryMetrics(
    Metrics* metrics, size_t result_search_cells_size,
    size_t /*open_queue_size*/) const {
  if (!metrics) {
    return;
  }
  metrics->search_cell_capacity = cells_.capacity();
  metrics->memory_search_cells_bytes =
      static_cast<uint64_t>(cells_.capacity()) * sizeof(SearchCell);

  metrics->memory_adjacency_outer_bytes =
      static_cast<uint64_t>(adjacency_.capacity()) * sizeof(std::vector<uint32_t>);
  metrics->adjacency_edges = 0;
  metrics->adjacency_capacity = 0;
  for (const auto& neighbors : adjacency_) {
    metrics->adjacency_edges += neighbors.size();
    metrics->adjacency_capacity += neighbors.capacity();
  }
  metrics->memory_adjacency_ids_bytes =
      metrics->adjacency_capacity * sizeof(uint32_t);
  metrics->memory_edge_cache_outer_bytes =
      static_cast<uint64_t>(adjacency_edge_free_.capacity()) *
      sizeof(std::vector<uint8_t>);
  metrics->memory_edge_cache_state_bytes = 0;
  for (const auto& states : adjacency_edge_free_) {
    metrics->memory_edge_cache_state_bytes +=
        states.capacity() * sizeof(uint8_t);
  }
  metrics->memory_edge_cache_bytes = metrics->memory_edge_cache_outer_bytes +
                                     metrics->memory_edge_cache_state_bytes;

  metrics->memory_overlay_adjacency_bytes =
      static_cast<uint64_t>(temp_overlay_adjacency_.capacity()) *
      sizeof(std::vector<uint32_t>);
  for (const auto& neighbors : temp_overlay_adjacency_) {
    metrics->memory_overlay_adjacency_bytes +=
        neighbors.capacity() * sizeof(uint32_t);
  }
  metrics->memory_overlay_adjacency_bytes +=
      static_cast<uint64_t>(base_overlay_adjacency_.bucket_count()) *
      sizeof(void*);
  for (const auto& entry : base_overlay_adjacency_) {
    metrics->memory_overlay_adjacency_bytes +=
        sizeof(entry) + entry.second.capacity() * sizeof(uint32_t);
  }

  metrics->bin_count = bins_.size();
  metrics->bin_entries = 0;
  metrics->bin_capacity = 0;
  for (const auto& kv : bins_) {
    metrics->bin_entries += kv.second.size();
    metrics->bin_capacity += kv.second.capacity();
  }
  metrics->memory_bins_outer_bytes =
      static_cast<uint64_t>(bins_.size()) * sizeof(std::vector<uint32_t>);
  metrics->memory_bins_ids_bytes = metrics->bin_capacity * sizeof(uint32_t);

  metrics->memory_result_cells_bytes =
      static_cast<uint64_t>(result_search_cells_size) * sizeof(AABB2);
  metrics->memory_open_queue_bytes = metrics->max_queue_size * sizeof(QueueItem);
}

PlanResult MultiResolutionThetaPlanner::plan(const Point2& start,
                                             const Point2& goal,
                                             Metrics* metrics,
                                             bool profile_diagnostics) {
  PlanResult result;
  if (!prepared_) {
    prepare(metrics);
  }

  const double query_start_ms = nowMs();
  const double profile_start_ms = query_start_ms;
  const double query_start_cpu_ms = processCpuMs();
  if (metrics) {
    metrics->start_cpu = currentCpu();
  }

  clearQueryOverlay();
  ++query_id_;
  if (query_id_ == 0) {
    // Very unlikely wraparound guard: make old lazy states impossible to reuse.
    query_id_ = 1;
    for (SearchCell& cell : cells_) {
      cell.last_query_id = 0;
    }
  }

  if (!map_.isFreePoint(start) || !map_.isFreePoint(goal)) {
    if (metrics) {
      metrics->query_ms = nowMs() - query_start_ms;
      metrics->query_cpu_ms = processCpuMs() - query_start_cpu_ms;
      metrics->end_cpu = currentCpu();
    }
    clearQueryOverlay();
    return result;
  }

  const double endpoint_start_ms = profile_diagnostics ? nowMs() : 0.0;
  const uint32_t start_id = createEndpointOverlay(start, metrics);
  const uint32_t goal_id = createEndpointOverlay(goal, metrics);
  if (start_id != kInvalidCell && goal_id != kInvalidCell) {
    buildQueryOverlayAdjacency(metrics);
  }
  if (profile_diagnostics && metrics) {
    metrics->profile_endpoint_overlay_ms = nowMs() - endpoint_start_ms;
    metrics->profile_clock_samples += 2;
  }
  if (metrics) {
    metrics->search_nodes = base_cell_count_ + temp_cell_ids_.size();
  }

  if (start_id == kInvalidCell || goal_id == kInvalidCell) {
    if (metrics) {
      metrics->query_ms = nowMs() - query_start_ms;
      metrics->query_cpu_ms = processCpuMs() - query_start_cpu_ms;
      metrics->end_cpu = currentCpu();
    }
    clearQueryOverlay();
    return result;
  }

  std::unordered_map<uint64_t, uint8_t> search_los_cache;
  if (config_.use_search_los_cache) search_los_cache.reserve(262144);
  auto searchLos = [&](uint32_t a_id, uint32_t b_id) {
    const Point2& a = cells_[a_id].center;
    const Point2& b = cells_[b_id].center;
    if (config_.max_los_shortcut_m > 0.0 &&
        distance(a, b) > config_.max_los_shortcut_m) {
      return false;
    }
    uint64_t key = 0;
    if (config_.use_search_los_cache) {
      const uint32_t low = std::min(a_id, b_id);
      const uint32_t high = std::max(a_id, b_id);
      key = (static_cast<uint64_t>(low) << 32U) | high;
      const auto cached = search_los_cache.find(key);
      if (cached != search_los_cache.end()) {
        if (metrics) ++metrics->los_cache_hits;
        return cached->second != 0U;
      }
    }
    const bool visible = config_.use_hierarchical_search_los
                             ? los_.checkHierarchical(a, b, metrics)
                             : los_.check(a, b, metrics);
    if (config_.use_search_los_cache) {
      search_los_cache.emplace(key, static_cast<uint8_t>(visible));
    }
    return visible;
  };

  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>>
      open;
  touchCell(start_id);
  touchCell(goal_id);
  cells_[start_id].g = 0.0f;
  cells_[start_id].predecessor = start_id;
  cells_[start_id].opened = true;
  open.push(QueueItem{heuristicToPoint(start_id, goal), start_id});
  if (metrics) {
    ++metrics->open_pushes;
    metrics->max_queue_size =
        std::max<uint64_t>(metrics->max_queue_size, open.size());
  }

  const double propagate_start_ms = nowMs();
  bool found = false;
  std::vector<uint32_t> neighbors;
  std::vector<uint8_t> neighbor_edge_states;
  std::vector<uint32_t> pull_neighbors;
  neighbors.reserve(32);
  pull_neighbors.reserve(32);
  while (!open.empty()) {
    const double heap_pop_start_ms = profile_diagnostics ? nowMs() : 0.0;
    const QueueItem item = open.top();
    open.pop();
    if (profile_diagnostics && metrics) {
      metrics->profile_heap_pop_ms += nowMs() - heap_pop_start_ms;
      metrics->profile_clock_samples += 2;
    }
    if (metrics) {
      ++metrics->open_pops;
    }
    const double node_start_ms = profile_diagnostics ? nowMs() : 0.0;
    if (item.cell_id >= cells_.size() || !isActive(item.cell_id)) {
      if (profile_diagnostics && metrics) {
        metrics->profile_node_processing_ms += nowMs() - node_start_ms;
        metrics->profile_clock_samples += 2;
      }
      continue;
    }

    touchCell(item.cell_id);
    SearchCell& current = cells_[item.cell_id];
    if (current.closed) {
      if (profile_diagnostics && metrics) {
        metrics->profile_node_processing_ms += nowMs() - node_start_ms;
        metrics->profile_clock_samples += 2;
      }
      continue;
    }
    if (config_.use_lazy_los && item.cell_id != start_id) {
      bool parent_visible = current.predecessor != kInvalidCell &&
                            isActive(current.predecessor) &&
                            searchLos(current.predecessor, item.cell_id);
      if (!parent_visible) {
        uint32_t best_parent = kInvalidCell;
        float best_g = std::numeric_limits<float>::infinity();
        queryNeighborCells(item.cell_id, pull_neighbors);
        for (uint32_t pull_id : pull_neighbors) {
          if (pull_id >= cells_.size() || !isActive(pull_id)) continue;
          touchCell(pull_id);
          const SearchCell& pull_cell = cells_[pull_id];
          if (!pull_cell.closed || !std::isfinite(pull_cell.g)) continue;
          const float pulled_g = pull_cell.g +
              static_cast<float>(distance(pull_cell.center, current.center));
          if (pulled_g + static_cast<float>(config_.epsilon) >= best_g) continue;
          if (!searchLos(pull_id, item.cell_id)) continue;
          best_g = pulled_g;
          best_parent = pull_id;
        }
        if (best_parent == kInvalidCell) {
          continue;
        }
        current.predecessor = best_parent;
        current.g = best_g;
      }
    }
    current.closed = true;
    if (metrics) {
      ++metrics->closed_nodes;
    }
    if (item.cell_id == goal_id) {
      found = true;
      if (profile_diagnostics && metrics) {
        metrics->profile_node_processing_ms += nowMs() - node_start_ms;
        metrics->profile_clock_samples += 2;
      }
      break;
    }
    if (metrics && metrics->closed_nodes > config_.max_closed_nodes) {
      break;
    }
    if (config_.max_query_ms > 0.0 &&
        (nowMs() - query_start_ms) > config_.max_query_ms) {
      break;
    }

    if (profile_diagnostics && metrics) {
      metrics->profile_node_processing_ms += nowMs() - node_start_ms;
      metrics->profile_clock_samples += 2;
    }
    const double neighbor_generation_start_ms =
        profile_diagnostics ? nowMs() : 0.0;
    queryNeighborCells(item.cell_id, neighbors, &neighbor_edge_states);
    if (profile_diagnostics && metrics) {
      metrics->profile_neighbor_generation_ms +=
          nowMs() - neighbor_generation_start_ms;
      metrics->profile_clock_samples += 2;
    }
    for (size_t neighbor_index = 0; neighbor_index < neighbors.size();
         ++neighbor_index) {
      const uint32_t neighbor_id = neighbors[neighbor_index];
      const double neighbor_filter_start_ms =
          profile_diagnostics ? nowMs() : 0.0;
      if (neighbor_id >= cells_.size() || !isActive(neighbor_id)) {
        if (profile_diagnostics && metrics) {
          metrics->profile_neighbor_filter_ms +=
              nowMs() - neighbor_filter_start_ms;
          metrics->profile_clock_samples += 2;
        }
        continue;
      }
      touchCell(neighbor_id);
      SearchCell& neighbor = cells_[neighbor_id];
      if (neighbor.closed) {
        if (profile_diagnostics && metrics) {
          metrics->profile_neighbor_filter_ms +=
              nowMs() - neighbor_filter_start_ms;
          metrics->profile_clock_samples += 2;
        }
        continue;
      }

      const uint32_t candidate_parent = item.cell_id;
      if (metrics) ++metrics->adjacency_candidate_checks;
      if (profile_diagnostics && metrics) {
        metrics->profile_neighbor_filter_ms +=
            nowMs() - neighbor_filter_start_ms;
        metrics->profile_clock_samples += 2;
      }
      uint64_t edge_cells = 0;
      const double collision_start_ms = profile_diagnostics ? nowMs() : 0.0;
      const bool cached_edge = neighbor_index < neighbor_edge_states.size() &&
                               neighbor_edge_states[neighbor_index] <= 1U;
      const bool blocked = cached_edge
          ? neighbor_edge_states[neighbor_index] == 0U
          : map_.segmentMayHitObstacle(current.center, neighbor.center,
                                       &edge_cells);
      if (metrics) {
        if (cached_edge) {
          ++metrics->edge_cache_hits;
        } else {
          ++metrics->online_edge_dda_checks;
        }
      }
      if (blocked) {
        if (profile_diagnostics && metrics) {
          metrics->profile_collision_check_ms += nowMs() - collision_start_ms;
          metrics->profile_clock_samples += 2;
        }
        if (metrics) {
          ++metrics->los_blocked;
          metrics->los_cells_visited += edge_cells;
        }
        continue;
      }
      if (profile_diagnostics && metrics) {
        metrics->profile_collision_check_ms += nowMs() - collision_start_ms;
        metrics->profile_clock_samples += 2;
      }
      if (metrics) metrics->los_cells_visited += edge_cells;
      const double relaxation_start_ms = profile_diagnostics ? nowMs() : 0.0;
      const float candidate_g = current.g +
          static_cast<float>(distance(current.center, neighbor.center));

      if (!neighbor.opened ||
          candidate_g + static_cast<float>(config_.epsilon) < neighbor.g) {
        neighbor.g = candidate_g;
        neighbor.predecessor = candidate_parent;
        neighbor.opened = true;
        open.push(QueueItem{candidate_g + heuristicToPoint(neighbor_id, goal),
                            neighbor_id});
        if (metrics) {
          ++metrics->open_pushes;
          metrics->max_queue_size =
              std::max<uint64_t>(metrics->max_queue_size, open.size());
        }
      }
      if (profile_diagnostics && metrics) {
        metrics->profile_relaxation_push_ms += nowMs() - relaxation_start_ms;
        metrics->profile_clock_samples += 2;
      }
    }
  }
  if (metrics) {
    metrics->propagate_ms = nowMs() - propagate_start_ms;
    if (profile_diagnostics) metrics->profile_search_ms = metrics->propagate_ms;
  }

  const double extract_start_ms = nowMs();
  const double backtrack_start_ms = profile_diagnostics ? nowMs() : 0.0;
  std::vector<uint32_t> path_cell_ids;
  if (found) {
    std::vector<Point2> reversed;
    uint32_t current_id = goal_id;
    for (uint64_t guard = 0; guard < cells_.size() + 1; ++guard) {
      reversed.push_back(cells_[current_id].center);
      path_cell_ids.push_back(current_id);
      if (current_id == start_id) {
        break;
      }
      const uint32_t pred = cells_[current_id].predecessor;
      if (pred == kInvalidCell || pred >= cells_.size() || !isActive(pred)) {
        reversed.clear();
        break;
      }
      current_id = pred;
    }
    if (!reversed.empty() &&
        distance(reversed.back(), cells_[start_id].center) <= 1e-9) {
      result.path.assign(reversed.rbegin(), reversed.rend());
      result.found = true;
      if (profile_diagnostics && metrics) {
        metrics->profile_backtrack_ms = nowMs() - backtrack_start_ms;
        metrics->profile_clock_samples += 2;
      }
      const double validation_start_ms = profile_diagnostics ? nowMs() : 0.0;
      result.collision_free = validatePathCollisionFree(result.path, los_, metrics);
      if (profile_diagnostics && metrics) {
        metrics->profile_final_validation_ms = nowMs() - validation_start_ms;
        metrics->profile_clock_samples += 2;
      }
    }
  }
  if (profile_diagnostics && metrics && metrics->profile_backtrack_ms == 0.0) {
    metrics->profile_backtrack_ms = nowMs() - backtrack_start_ms;
    metrics->profile_clock_samples += 2;
  }

  const double planning_end_ms = nowMs();
  const double planning_end_cpu_ms = processCpuMs();
  if (metrics) {
    metrics->path_extract_ms = planning_end_ms - extract_start_ms;
    metrics->query_ms = planning_end_ms - query_start_ms;
    metrics->query_cpu_ms = planning_end_cpu_ms - query_start_cpu_ms;
    metrics->planning_peak_memory_mb = peakMemoryMb();
    metrics->path_found = result.found;
    metrics->collision_free = result.collision_free;
    metrics->path_length_m = pathLength(result.path);
    metrics->path_waypoints = result.path.size();
    metrics->query_cpu_utilization_percent =
        metrics->query_ms > 0.0 ? 100.0 * metrics->query_cpu_ms / metrics->query_ms
                                : 0.0;
    metrics->end_cpu = currentCpu();
  }

  const double visualization_start_ms = nowMs();
  if (metrics) {
    result.expanded_cells.reserve(metrics->closed_nodes);
  }
  for (uint32_t id = 0; id < cells_.size(); ++id) {
    if (!isActive(id)) continue;
    const SearchCell& cell = cells_[id];
    if (cell.last_query_id != query_id_) continue;
    if (cell.closed) {
      result.expanded_cells.push_back(cell.box);
    } else if (cell.opened) {
      result.open_cells.push_back(cell.box);
    }
  }

  result.path_node_cells.reserve(path_cell_ids.size());
  for (uint32_t id : path_cell_ids) {
    result.path_node_cells.push_back(cells_[id].box);
  }

  result.search_cells.reserve(base_cell_count_ + temp_cell_ids_.size());
  for (uint32_t i = 0; i < base_cell_count_; ++i) {
    if (inactive_base_cells_.count(i) == 0U) {
      result.search_cells.push_back(cells_[i].box);
    }
  }
  for (uint32_t id : temp_cell_ids_) {
    if (id < cells_.size()) {
      result.search_cells.push_back(cells_[id].box);
    }
  }

  if (metrics) {
    metrics->search_nodes = result.search_cells.size();
    metrics->visualization_extract_ms = nowMs() - visualization_start_ms;
    if (profile_diagnostics) {
      metrics->profile_visualization_ms = metrics->visualization_extract_ms;
      metrics->profile_total_ms = nowMs() - profile_start_ms;
    }
    metrics->visualization_closed_nodes = result.expanded_cells.size();
    metrics->visualization_open_nodes = result.open_cells.size();
    metrics->overlay_query_scan_tests_avoided =
        overlay_query_scan_tests_avoided_;
    recordMemoryMetrics(metrics, result.search_cells.size(), open.size());
  }

  clearQueryOverlay();
  return result;
}

void MultiResolutionThetaPlanner::prepareBaseSearchCells(Metrics* metrics) {
  cells_.clear();
  bins_.clear();
  adjacency_.clear();
  adjacency_edge_free_.clear();
  base_cell_count_ = 0;
  temp_cell_ids_.clear();
  inactive_base_cells_.clear();

  const double tile = config_.max_search_cell_width_m;
  for (double y = 0.0; y < map_.height(); y += tile) {
    for (double x = 0.0; x < map_.width(); x += tile) {
      const AABB2 box{x, y, std::min(x + tile, map_.width()),
                      std::min(y + tile, map_.height())};
      buildBaseCellRecursive(box, metrics);
    }
  }
  base_cell_count_ = static_cast<uint32_t>(cells_.size());
  std::cerr << "pointcloud_prepare search_cells=" << base_cell_count_ << " building_bins\n";
  buildSpatialBins();
  std::cerr << "pointcloud_prepare bins=" << bins_.size() << " building_adjacency\n";
  buildBaseAdjacency();
  buildStaticEdgeCache(metrics);
  uint64_t debug_edges = 0;
  for (const auto& neighbors : adjacency_) debug_edges += neighbors.size();
  std::cerr << "pointcloud_prepare adjacency_complete edges=" << debug_edges << "\n";
  if (metrics) {
    metrics->adjacency_candidate_checks = adjacency_candidate_checks_;
  }
}

void MultiResolutionThetaPlanner::buildBaseCellRecursive(const AABB2& box,
                                                         Metrics* metrics) {
  const double width = std::max(box.width(), box.height());
  if (!map_.isFreePoint(clampedCenter(box)) &&
      width <= config_.min_search_resolution_m + 1e-12) {
    return;
  }

  const bool representable = canRepresentAsFreeCell(box);
  if (representable) {
    addSearchCell(box, false, false);
    return;
  }

  if (width <= config_.min_search_resolution_m + 1e-12) {
    if (map_.isFreePoint(clampedCenter(box))) {
      addSearchCell(box, false, false);
    }
    return;
  }

  if (metrics) {
    ++metrics->refine_count;
  }
  const double mid_x = 0.5 * (box.min_x + box.max_x);
  const double mid_y = 0.5 * (box.min_y + box.max_y);
  const AABB2 children[4] = {
      AABB2{box.min_x, box.min_y, mid_x, mid_y},
      AABB2{mid_x, box.min_y, box.max_x, mid_y},
      AABB2{box.min_x, mid_y, mid_x, box.max_y},
      AABB2{mid_x, mid_y, box.max_x, box.max_y},
  };
  for (const AABB2& child : children) {
    if (child.width() > 1e-12 && child.height() > 1e-12) {
      buildBaseCellRecursive(child, metrics);
    }
  }
}

void MultiResolutionThetaPlanner::addSearchCell(const AABB2& box,
                                                bool temporary,
                                                bool exact_endpoint) {
  SearchCell cell;
  cell.box = box;
  cell.center = exact_endpoint ? Point2{0.5 * (box.min_x + box.max_x),
                                        0.5 * (box.min_y + box.max_y)}
                               : clampedCenter(box);
  cell.width = std::max(box.width(), box.height());
  cell.temporary = temporary;
  cell.exact_endpoint = exact_endpoint;
  cells_.push_back(cell);
}

uint32_t MultiResolutionThetaPlanner::addTemporaryCell(const AABB2& box,
                                                       bool exact_endpoint) {
  const uint32_t id = static_cast<uint32_t>(cells_.size());
  addSearchCell(box, true, exact_endpoint);
  temp_cell_ids_.push_back(id);
  return id;
}

void MultiResolutionThetaPlanner::buildSpatialBins() {
  const double bin = config_.max_search_cell_width_m;
  for (uint32_t cell_id = 0; cell_id < cells_.size(); ++cell_id) {
    const AABB2& box = cells_[cell_id].box;
    const int64_t min_x = floorToInt(box.min_x / bin);
    const int64_t max_x = floorToInt(std::nextafter(box.max_x, box.min_x) / bin);
    const int64_t min_y = floorToInt(box.min_y / bin);
    const int64_t max_y = floorToInt(std::nextafter(box.max_y, box.min_y) / bin);
    for (int64_t y = min_y; y <= max_y; ++y) {
      for (int64_t x = min_x; x <= max_x; ++x) {
        bins_[binKey(x, y)].push_back(cell_id);
      }
    }
  }
}

void MultiResolutionThetaPlanner::buildBaseAdjacency() {
  adjacency_candidate_checks_ = 0;
  adjacency_.clear();
  adjacency_.resize(base_cell_count_);
  for (uint32_t cell_id = 0; cell_id < base_cell_count_; ++cell_id) {
    adjacency_[cell_id] = baseNeighborCells(cell_id);
  }
}

void MultiResolutionThetaPlanner::buildStaticEdgeCache(Metrics* metrics) {
  const double start_ms = nowMs();
  adjacency_edge_free_.clear();
  adjacency_edge_free_.resize(base_cell_count_);
  uint64_t free_edges = 0;
  uint64_t blocked_edges = 0;
  for (uint32_t from = 0; from < base_cell_count_; ++from) {
    auto& states = adjacency_edge_free_[from];
    states.reserve(adjacency_[from].size());
    for (uint32_t to : adjacency_[from]) {
      const bool free =
          !map_.segmentMayHitObstacle(cells_[from].center, cells_[to].center);
      states.push_back(static_cast<uint8_t>(free));
      free_edges += free ? 1U : 0U;
      blocked_edges += free ? 0U : 1U;
    }
  }
  if (metrics) {
    metrics->edge_cache_build_ms = nowMs() - start_ms;
    metrics->edge_cache_entries = free_edges + blocked_edges;
    metrics->edge_cache_free = free_edges;
    metrics->edge_cache_blocked = blocked_edges;
  }
}

void MultiResolutionThetaPlanner::touchCell(uint32_t cell_id) {
  SearchCell& cell = cells_[cell_id];
  if (cell.last_query_id == query_id_) {
    return;
  }
  cell.last_query_id = query_id_;
  cell.g = std::numeric_limits<float>::infinity();
  cell.predecessor = kInvalidCell;
  cell.opened = false;
  cell.closed = false;
}

void MultiResolutionThetaPlanner::clearQueryOverlay() {
  if (cells_.size() > base_cell_count_) {
    cells_.resize(base_cell_count_);
  }
  temp_cell_ids_.clear();
  inactive_base_cells_.clear();
  temp_overlay_adjacency_.clear();
  base_overlay_adjacency_.clear();
  overlay_query_scan_tests_avoided_ = 0;
}

uint32_t MultiResolutionThetaPlanner::createEndpointOverlay(const Point2& point,
                                                            Metrics* metrics) {
  const uint32_t base_id = findBaseCellContaining(point);
  if (base_id == kInvalidCell) {
    return kInvalidCell;
  }

  std::vector<uint32_t> patch_ids;
  const SearchCell& base = cells_[base_id];
  if (base.width > config_.min_search_resolution_m + 1e-12) {
    inactive_base_cells_.insert(base_id);
    buildEndpointPatchRecursive(base.box, point, patch_ids, metrics);
  } else {
    patch_ids.push_back(base_id);
  }

  const double half = config_.min_search_resolution_m * 0.25;
  const AABB2 exact_box{std::max(0.0, point.x - half),
                        std::max(0.0, point.y - half),
                        std::min(map_.width(), point.x + half),
                        std::min(map_.height(), point.y + half)};
  const uint32_t exact_id = addTemporaryCell(exact_box, true);
  cells_[exact_id].center = point;
  return exact_id;
}

void MultiResolutionThetaPlanner::buildQueryOverlayAdjacency(Metrics* metrics) {
  const double start_ms = nowMs();
  temp_overlay_adjacency_.clear();
  temp_overlay_adjacency_.resize(temp_cell_ids_.size());
  base_overlay_adjacency_.clear();
  base_overlay_adjacency_.reserve(temp_cell_ids_.size() * 2U);

  uint64_t geometric_tests = 0;
  uint64_t entries = 0;
  for (uint32_t temp_id : temp_cell_ids_) {
    auto& neighbors = temp_overlay_adjacency_[temp_id - base_cell_count_];
    for (uint32_t base_id :
         activeBaseCellsAdjacentTo(cells_[temp_id].box, &geometric_tests)) {
      neighbors.push_back(base_id);
      base_overlay_adjacency_[base_id].push_back(temp_id);
      entries += 2U;
    }
    for (uint32_t other_id : temp_cell_ids_) {
      if (other_id == temp_id) continue;
      ++geometric_tests;
      if (areAdjacent(cells_[temp_id].box, cells_[other_id].box)) {
        neighbors.push_back(other_id);
        ++entries;
      }
    }
  }

  if (metrics) {
    metrics->overlay_adjacency_build_ms = nowMs() - start_ms;
    metrics->overlay_temp_nodes = temp_cell_ids_.size();
    metrics->overlay_adjacency_entries = entries;
    metrics->overlay_build_geometric_tests = geometric_tests;
  }
}

void MultiResolutionThetaPlanner::buildEndpointPatchRecursive(
    const AABB2& box, const Point2& point, std::vector<uint32_t>& patch_ids,
    Metrics* metrics) {
  const double width = std::max(box.width(), box.height());
  if (width <= config_.min_search_resolution_m + 1e-12) {
    if (map_.isFreePoint(clampedCenter(box))) {
      patch_ids.push_back(addTemporaryCell(box, false));
    }
    return;
  }

  if (metrics) {
    ++metrics->refine_count;
  }
  const double mid_x = 0.5 * (box.min_x + box.max_x);
  const double mid_y = 0.5 * (box.min_y + box.max_y);
  const AABB2 children[4] = {
      AABB2{box.min_x, box.min_y, mid_x, mid_y},
      AABB2{mid_x, box.min_y, box.max_x, mid_y},
      AABB2{box.min_x, mid_y, mid_x, box.max_y},
      AABB2{mid_x, mid_y, box.max_x, box.max_y},
  };
  for (const AABB2& child : children) {
    if (child.width() <= 1e-12 || child.height() <= 1e-12) {
      continue;
    }
    if (child.contains(point)) {
      buildEndpointPatchRecursive(child, point, patch_ids, metrics);
    } else if (canRepresentAsFreeCell(child)) {
      patch_ids.push_back(addTemporaryCell(child, false));
    } else {
      buildEndpointPatchRecursive(child, point, patch_ids, metrics);
    }
  }
}

bool MultiResolutionThetaPlanner::canRepresentAsFreeCell(
    const AABB2& box) const {
  return map_.isFreeAabb(box);
}

int64_t MultiResolutionThetaPlanner::binKey(int64_t x, int64_t y) const {
  const uint64_t ux = static_cast<uint32_t>(x);
  const uint64_t uy = static_cast<uint32_t>(y);
  return static_cast<int64_t>((ux << 32U) ^ uy);
}

uint32_t MultiResolutionThetaPlanner::findBaseCellContaining(
    const Point2& point) const {
  const double bin = config_.max_search_cell_width_m;
  const int64_t bx = floorToInt(point.x / bin);
  const int64_t by = floorToInt(point.y / bin);
  const auto it = bins_.find(binKey(bx, by));
  if (it == bins_.end()) {
    return kInvalidCell;
  }
  for (uint32_t cell_id : it->second) {
    if (cell_id >= base_cell_count_) {
      continue;
    }
    const AABB2& box = cells_[cell_id].box;
    if (box.min_x <= point.x && point.x < box.max_x && box.min_y <= point.y &&
        point.y < box.max_y) {
      return cell_id;
    }
  }
  return kInvalidCell;
}

std::vector<uint32_t> MultiResolutionThetaPlanner::baseNeighborCells(
    uint32_t cell_id) const {
  std::vector<uint32_t> neighbors;
  std::unordered_set<uint32_t> seen;
  const AABB2& box = cells_[cell_id].box;
  const double bin = config_.max_search_cell_width_m;
  const double eps = bin * 0.25;
  const int64_t min_x = floorToInt((box.min_x - eps) / bin);
  const int64_t max_x = floorToInt((box.max_x + eps) / bin);
  const int64_t min_y = floorToInt((box.min_y - eps) / bin);
  const int64_t max_y = floorToInt((box.max_y + eps) / bin);

  for (int64_t y = min_y; y <= max_y; ++y) {
    for (int64_t x = min_x; x <= max_x; ++x) {
      const auto it = bins_.find(binKey(x, y));
      if (it == bins_.end()) {
        continue;
      }
      for (uint32_t other_id : it->second) {
        ++adjacency_candidate_checks_;
        if (other_id >= base_cell_count_ || other_id == cell_id ||
            seen.count(other_id) != 0U) {
          continue;
        }
        if (areAdjacent(box, cells_[other_id].box)) {
          neighbors.push_back(other_id);
          seen.insert(other_id);
        }
      }
    }
  }
  return neighbors;
}

std::vector<uint32_t> MultiResolutionThetaPlanner::activeBaseCellsAdjacentTo(
    const AABB2& box, uint64_t* geometric_tests) const {
  std::vector<uint32_t> out;
  std::unordered_set<uint32_t> seen;
  const double bin = config_.max_search_cell_width_m;
  const double eps = bin * 0.25;
  const int64_t min_x = floorToInt((box.min_x - eps) / bin);
  const int64_t max_x = floorToInt((box.max_x + eps) / bin);
  const int64_t min_y = floorToInt((box.min_y - eps) / bin);
  const int64_t max_y = floorToInt((box.max_y + eps) / bin);
  for (int64_t y = min_y; y <= max_y; ++y) {
    for (int64_t x = min_x; x <= max_x; ++x) {
      const auto it = bins_.find(binKey(x, y));
      if (it == bins_.end()) {
        continue;
      }
      for (uint32_t id : it->second) {
        if (id >= base_cell_count_ || inactive_base_cells_.count(id) != 0U ||
            seen.count(id) != 0U) {
          continue;
        }
        if (geometric_tests) ++*geometric_tests;
        if (areAdjacent(box, cells_[id].box)) {
          out.push_back(id);
          seen.insert(id);
        }
      }
    }
  }
  return out;
}

void MultiResolutionThetaPlanner::queryNeighborCells(
    uint32_t cell_id, std::vector<uint32_t>& neighbors,
    std::vector<uint8_t>* edge_states) const {
  neighbors.clear();
  if (edge_states) edge_states->clear();
  auto add = [&](uint32_t id, uint8_t edge_state = 2U) {
    if (id == cell_id || id >= cells_.size() || !isActive(id) ||
        std::find(neighbors.begin(), neighbors.end(), id) != neighbors.end()) {
      return;
    }
    neighbors.push_back(id);
    if (edge_states) edge_states->push_back(edge_state);
  };

  overlay_query_scan_tests_avoided_ += temp_cell_ids_.size();
  if (cell_id < base_cell_count_ && inactive_base_cells_.count(cell_id) == 0U) {
    if (cell_id < adjacency_.size()) {
      for (size_t index = 0; index < adjacency_[cell_id].size(); ++index) {
        const uint32_t id = adjacency_[cell_id][index];
        if (inactive_base_cells_.count(id) == 0U) {
          const uint8_t state =
              cell_id < adjacency_edge_free_.size() &&
                      index < adjacency_edge_free_[cell_id].size()
                  ? adjacency_edge_free_[cell_id][index]
                  : 2U;
          add(id, state);
        }
      }
    }
    const auto overlay = base_overlay_adjacency_.find(cell_id);
    if (overlay != base_overlay_adjacency_.end()) {
      for (uint32_t id : overlay->second) add(id);
    }
  } else if (cell_id >= base_cell_count_) {
    const size_t index = cell_id - base_cell_count_;
    if (index < temp_overlay_adjacency_.size()) {
      for (uint32_t id : temp_overlay_adjacency_[index]) add(id);
    }
  }
}

bool MultiResolutionThetaPlanner::areAdjacent(const AABB2& a,
                                              const AABB2& b) const {
  const double eps = config_.min_search_resolution_m * 0.25;
  const double dx = std::max({a.min_x - b.max_x, b.min_x - a.max_x, 0.0});
  const double dy = std::max({a.min_y - b.max_y, b.min_y - a.max_y, 0.0});
  return dx <= eps && dy <= eps;
}

bool MultiResolutionThetaPlanner::isActive(uint32_t cell_id) const {
  if (cell_id >= cells_.size()) {
    return false;
  }
  if (cell_id < base_cell_count_) {
    return inactive_base_cells_.count(cell_id) == 0U;
  }
  return true;
}

float MultiResolutionThetaPlanner::edgeCost(uint32_t a, uint32_t b) const {
  return static_cast<float>(distance(cells_[a].center, cells_[b].center));
}

float MultiResolutionThetaPlanner::heuristicToPoint(uint32_t a,
                                                    const Point2& goal) const {
  return static_cast<float>(distance(cells_[a].center, goal));
}

Point2 MultiResolutionThetaPlanner::clampedCenter(const AABB2& box) const {
  const double eps = map_.minCellWidth() * 0.25;
  return Point2{
      std::clamp(0.5 * (box.min_x + box.max_x), eps, map_.width() - eps),
      std::clamp(0.5 * (box.min_y + box.max_y), eps, map_.height() - eps)};
}

MultiResolutionThetaConfig multiResolutionConfigForScenario(
    double scenario_search_resolution_m) {
  MultiResolutionThetaConfig config;
  (void)scenario_search_resolution_m;
  // Hard requirement for this project version: the search layer also keeps
  // the 5 cm minimum resolution required by the occupancy map/specification.
  // Valid multires search cell widths are therefore 0.05 * 2^n.
  config.min_search_resolution_m = 0.05;
  config.obstacle_refine_resolution_m = 0.05;
  // 25.6 m = 0.05 m * 512. This keeps large free-space cells coarse while
  // remaining exactly aligned with the 5 cm quadtree hierarchy.
  config.max_search_cell_width_m =
      nextPowerOfTwoMultiple(config.min_search_resolution_m * 512.0,
                             config.min_search_resolution_m);
  config.max_closed_nodes = 5000000;
  config.max_query_ms = 60000.0;
  // Keep multires shortcut checks uncapped in this architecture version. The
  // query overlay may connect small endpoint cells to neighboring large cells;
  // final collision validation is still performed on the 5 cm occupancy map.
  config.max_los_shortcut_m = 36.3;
  config.use_lazy_los = false;
  config.use_hierarchical_search_los = false;
  config.use_search_los_cache = false;
  return config;
}

}  // namespace planner2d
