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
  metrics->memory_alt_bytes = 0;
  for (const auto& distances : landmark_distances_) {
    metrics->memory_alt_bytes += distances.capacity() * sizeof(float);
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

  query_start_proxy_id_ = findBaseCellContaining(start);
  query_goal_proxy_id_ = findBaseCellContaining(goal);
  const auto proxy_radius = [&](uint32_t id) {
    if (id == kInvalidCell || id >= base_cell_count_) return 0.0;
    return 0.5 * std::hypot(cells_[id].box.width(), cells_[id].box.height());
  };
  // Mapping a path through either endpoint overlay back to its original base
  // SearchCell can add at most twice that cell's center-to-corner radius.
  query_alt_overlay_margin_ =
      2.0 * (proxy_radius(query_start_proxy_id_) +
             proxy_radius(query_goal_proxy_id_));
  active_metrics_ = metrics;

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
    queryNeighborCells(item.cell_id, neighbors);
    if (profile_diagnostics && metrics) {
      metrics->profile_neighbor_generation_ms +=
          nowMs() - neighbor_generation_start_ms;
      metrics->profile_clock_samples += 2;
    }
    for (uint32_t neighbor_id : neighbors) {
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
      if (map_.segmentMayHitObstacle(current.center, neighbor.center,
                                     &edge_cells)) {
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
  result.landmark_points.reserve(landmark_ids_.size());
  for (uint32_t id : landmark_ids_) {
    result.landmark_points.push_back(cells_[id].center);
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
    recordMemoryMetrics(metrics, result.search_cells.size(), open.size());
  }

  clearQueryOverlay();
  active_metrics_ = nullptr;
  return result;
}

void MultiResolutionThetaPlanner::prepareBaseSearchCells(Metrics* metrics) {
  cells_.clear();
  bins_.clear();
  adjacency_.clear();
  landmark_ids_.clear();
  landmark_distances_.clear();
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
  buildAltLandmarks(metrics);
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

std::vector<float> MultiResolutionThetaPlanner::relaxedGraphDistances(
    uint32_t source) const {
  struct DistanceItem {
    float distance = 0.0f;
    uint32_t id = kInvalidCell;
    bool operator>(const DistanceItem& other) const {
      return distance > other.distance;
    }
  };
  std::vector<float> distances(
      base_cell_count_, std::numeric_limits<float>::infinity());
  std::priority_queue<DistanceItem, std::vector<DistanceItem>,
                      std::greater<DistanceItem>> open;
  distances[source] = 0.0f;
  open.push(DistanceItem{0.0f, source});
  while (!open.empty()) {
    const DistanceItem item = open.top();
    open.pop();
    if (item.distance > distances[item.id] +
                            static_cast<float>(config_.epsilon)) {
      continue;
    }
    for (uint32_t neighbor : adjacency_[item.id]) {
      const float candidate = item.distance + edgeCost(item.id, neighbor);
      if (candidate + static_cast<float>(config_.epsilon) <
          distances[neighbor]) {
        distances[neighbor] = candidate;
        open.push(DistanceItem{candidate, neighbor});
      }
    }
  }
  return distances;
}

void MultiResolutionThetaPlanner::buildAltLandmarks(Metrics* metrics) {
  const double start_ms = nowMs();
  constexpr size_t kLandmarkCount = 8;
  if (base_cell_count_ == 0) return;

  std::vector<uint8_t> selected(base_cell_count_, 0U);
  std::vector<float> nearest(base_cell_count_,
                             std::numeric_limits<float>::infinity());
  uint32_t next = 0;
  for (uint32_t id = 1; id < base_cell_count_; ++id) {
    const double score = cells_[id].center.x + cells_[id].center.y;
    const double best = cells_[next].center.x + cells_[next].center.y;
    if (score < best) next = id;
  }

  const size_t count = std::min<size_t>(kLandmarkCount, base_cell_count_);
  landmark_ids_.reserve(count);
  landmark_distances_.reserve(count);
  for (size_t landmark = 0; landmark < count; ++landmark) {
    selected[next] = 1U;
    landmark_ids_.push_back(next);
    landmark_distances_.push_back(relaxedGraphDistances(next));
    const auto& distances = landmark_distances_.back();
    for (uint32_t id = 0; id < base_cell_count_; ++id) {
      nearest[id] = std::min(nearest[id], distances[id]);
    }
    if (landmark + 1 == count) break;

    uint32_t candidate = kInvalidCell;
    float farthest = -1.0f;
    for (uint32_t id = 0; id < base_cell_count_; ++id) {
      if (selected[id]) continue;
      if (!std::isfinite(nearest[id])) {
        candidate = id;
        break;
      }
      if (nearest[id] > farthest) {
        farthest = nearest[id];
        candidate = id;
      }
    }
    if (candidate == kInvalidCell) break;
    next = candidate;
  }
  if (metrics) {
    metrics->alt_build_ms = nowMs() - start_ms;
    metrics->alt_landmark_count = landmark_ids_.size();
    metrics->memory_alt_bytes =
        static_cast<uint64_t>(landmark_ids_.capacity()) * sizeof(uint32_t);
    for (const auto& distances : landmark_distances_) {
      metrics->memory_alt_bytes += distances.capacity() * sizeof(float);
    }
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
    const AABB2& box) const {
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
    uint32_t cell_id, std::vector<uint32_t>& neighbors) const {
  neighbors.clear();
  auto add = [&](uint32_t id) {
    if (id == cell_id || id >= cells_.size() || !isActive(id) ||
        std::find(neighbors.begin(), neighbors.end(), id) != neighbors.end()) {
      return;
    }
    neighbors.push_back(id);
  };

  const AABB2& box = cells_[cell_id].box;
  if (cell_id < base_cell_count_ && inactive_base_cells_.count(cell_id) == 0U) {
    if (cell_id < adjacency_.size()) {
      for (uint32_t id : adjacency_[cell_id]) {
        if (inactive_base_cells_.count(id) == 0U) {
          add(id);
        }
      }
    }
  } else {
    for (uint32_t id : activeBaseCellsAdjacentTo(box)) {
      add(id);
    }
  }

  for (uint32_t id : temp_cell_ids_) {
    if (id >= cells_.size() || id == cell_id) {
      continue;
    }
    if (areAdjacent(box, cells_[id].box)) {
      add(id);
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
  const float euclidean = static_cast<float>(distance(cells_[a].center, goal));
  if (active_metrics_) ++active_metrics_->alt_heuristic_evaluations;
  if (query_goal_proxy_id_ == kInvalidCell ||
      query_goal_proxy_id_ >= base_cell_count_) {
    return euclidean;
  }
  const uint32_t proxy = a < base_cell_count_
                             ? a
                             : findBaseCellContaining(cells_[a].center);
  if (proxy == kInvalidCell || proxy >= base_cell_count_) return euclidean;

  float alt = 0.0f;
  for (const auto& distances : landmark_distances_) {
    const float from = distances[proxy];
    const float to = distances[query_goal_proxy_id_];
    if (!std::isfinite(from) || !std::isfinite(to)) continue;
    if (active_metrics_) ++active_metrics_->alt_landmark_terms;
    alt = std::max(
        alt, std::max(0.0f, std::abs(from - to) -
                                static_cast<float>(query_alt_overlay_margin_)));
  }
  return std::max(euclidean, alt);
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
