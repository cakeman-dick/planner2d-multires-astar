#include "planner2d/lazy_theta_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace planner2d {

LazyThetaGridPlanner::LazyThetaGridPlanner(const SparseGridMap& map,
                                           LazyThetaGridConfig config)
    : map_(map), los_(map), config_(config) {}

PlanResult LazyThetaGridPlanner::plan(const Point2& start, const Point2& goal,
                                      Metrics* metrics) {
  PlanResult result;
  const double query_start_ms = nowMs();
  const double query_start_cpu_ms = processCpuMs();
  if (metrics) {
    metrics->start_cpu = currentCpu();
  }
  if (!map_.isFreePoint(start) || !map_.isFreePoint(goal)) {
    if (metrics) {
      metrics->query_ms = nowMs() - query_start_ms;
      metrics->query_cpu_ms = processCpuMs() - query_start_cpu_ms;
      metrics->end_cpu = currentCpu();
    }
    return result;
  }

  const GridIndex start_index = toGrid(start);
  const GridIndex goal_index = toGrid(goal);
  std::unordered_map<GridIndex, Node, GridHash> nodes;
  nodes.reserve(4096);
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>>
      open;

  auto searchLos = [&](const Point2& a, const Point2& b) {
    if (config_.max_los_shortcut_m > 0.0 &&
        distance(a, b) > config_.max_los_shortcut_m) {
      return false;
    }
    return los_.check(a, b, metrics);
  };

  auto& start_node = nodes[start_index];
  start_node.g = 0.0f;
  start_node.parent = start_index;
  start_node.opened = true;
  open.push(QueueItem{heuristic(start_index, goal_index), start_index});
  if (metrics) {
    ++metrics->open_pushes;
    metrics->max_queue_size = std::max<uint64_t>(metrics->max_queue_size, open.size());
  }

  const double propagate_start_ms = nowMs();
  bool found = false;
  while (!open.empty()) {
    const QueueItem item = open.top();
    open.pop();
    if (metrics) {
      ++metrics->open_pops;
    }

    auto node_it = nodes.find(item.index);
    if (node_it == nodes.end()) {
      continue;
    }
    Node& current = node_it->second;
    if (current.closed) {
      continue;
    }
    if (config_.max_query_ms > 0.0 &&
        (nowMs() - query_start_ms) > config_.max_query_ms) {
      break;
    }

    if (!(item.index == start_index)) {
      const Point2 parent_point = toPoint(current.parent);
      const Point2 current_point = toPoint(item.index);
      if (!searchLos(parent_point, current_point)) {
        if (!repairParent(item.index, current, nodes, metrics)) {
          current.closed = true;
          continue;
        }
      }
    }

    current.closed = true;
    if (metrics) {
      ++metrics->closed_nodes;
    }
    if (item.index == goal_index) {
      found = true;
      break;
    }
    if (metrics && metrics->closed_nodes > config_.max_closed_nodes) {
      break;
    }
    if (config_.max_query_ms > 0.0 &&
        (nowMs() - query_start_ms) > config_.max_query_ms) {
      break;
    }

    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const GridIndex neighbor{item.index.x + dx, item.index.y + dy};
        if (!inBounds(neighbor) || !isFreeGrid(neighbor)) {
          continue;
        }

        auto& neighbor_node = nodes[neighbor];
        if (neighbor_node.closed) {
          continue;
        }

        GridIndex candidate_parent = current.parent;
        const Node& parent_node = nodes[current.parent];
        float candidate_g = parent_node.g + edgeCost(current.parent, neighbor);
        if (!searchLos(toPoint(candidate_parent), toPoint(neighbor))) {
          candidate_parent = item.index;
          if (!searchLos(toPoint(candidate_parent), toPoint(neighbor))) {
            continue;
          }
          candidate_g = current.g + edgeCost(item.index, neighbor);
        }
        if (!neighbor_node.opened || candidate_g + 1e-5f < neighbor_node.g) {
          neighbor_node.g = candidate_g;
          neighbor_node.parent = candidate_parent;
          neighbor_node.opened = true;
          open.push(QueueItem{candidate_g + heuristic(neighbor, goal_index),
                              neighbor});
          if (metrics) {
            ++metrics->open_pushes;
            metrics->max_queue_size =
                std::max<uint64_t>(metrics->max_queue_size, open.size());
          }
        }
      }
    }
  }
  if (metrics) {
    metrics->propagate_ms = nowMs() - propagate_start_ms;
    metrics->search_nodes = nodes.size();
  }

  const double extract_start_ms = nowMs();
  if (found) {
    std::vector<Point2> reversed;
    GridIndex current = goal_index;
    reversed.push_back(goal);
    const Point2 goal_center = toPoint(goal_index);
    if (distance(goal, goal_center) > 1e-9) {
      reversed.push_back(goal_center);
    }
    for (uint64_t guard = 0; guard < nodes.size() + 1; ++guard) {
      if (current == start_index) {
        break;
      }
      const auto it = nodes.find(current);
      if (it == nodes.end()) {
        reversed.clear();
        break;
      }
      current = it->second.parent;
      reversed.push_back(toPoint(current));
    }
    const Point2 start_center = toPoint(start_index);
    if (!reversed.empty() && reversed.back().x == start_center.x &&
        reversed.back().y == start_center.y &&
        distance(start, start_center) > 1e-9) {
      reversed.push_back(start);
    }
    if (!reversed.empty() && distance(reversed.back(), start) <=
                                 config_.search_resolution_m) {
      result.path.assign(reversed.rbegin(), reversed.rend());
      result.found = true;
      result.collision_free = validatePathCollisionFree(result.path, los_, metrics);
    }
  }
  if (metrics) {
    metrics->path_extract_ms = nowMs() - extract_start_ms;
    metrics->query_ms = nowMs() - query_start_ms;
    metrics->path_found = result.found;
    metrics->collision_free = result.collision_free;
    metrics->path_length_m = pathLength(result.path);
    metrics->path_waypoints = result.path.size();
    metrics->query_cpu_ms = processCpuMs() - query_start_cpu_ms;
    metrics->query_cpu_utilization_percent =
        metrics->query_ms > 0.0 ? 100.0 * metrics->query_cpu_ms / metrics->query_ms
                                : 0.0;
    metrics->end_cpu = currentCpu();
  }

  return result;
}

LazyThetaGridPlanner::GridIndex LazyThetaGridPlanner::toGrid(
    const Point2& point) const {
  return GridIndex{static_cast<int32_t>(std::floor(point.x / config_.search_resolution_m)),
                   static_cast<int32_t>(std::floor(point.y / config_.search_resolution_m))};
}

Point2 LazyThetaGridPlanner::toPoint(const GridIndex& index) const {
  return Point2{(static_cast<double>(index.x) + 0.5) * config_.search_resolution_m,
                (static_cast<double>(index.y) + 0.5) * config_.search_resolution_m};
}

bool LazyThetaGridPlanner::isFreeGrid(const GridIndex& index) const {
  return map_.isFreePoint(toPoint(index));
}

bool LazyThetaGridPlanner::inBounds(const GridIndex& index) const {
  const Point2 point = toPoint(index);
  return 0.0 <= point.x && point.x < map_.width() && 0.0 <= point.y &&
         point.y < map_.height();
}

float LazyThetaGridPlanner::heuristic(const GridIndex& a,
                                      const GridIndex& b) const {
  return static_cast<float>(edgeCost(a, b));
}

float LazyThetaGridPlanner::edgeCost(const GridIndex& a,
                                     const GridIndex& b) const {
  const double dx = static_cast<double>(a.x - b.x) * config_.search_resolution_m;
  const double dy = static_cast<double>(a.y - b.y) * config_.search_resolution_m;
  return static_cast<float>(std::sqrt(dx * dx + dy * dy));
}

bool LazyThetaGridPlanner::repairParent(
    const GridIndex& index, Node& node,
    std::unordered_map<GridIndex, Node, GridHash>& nodes,
    Metrics* metrics) const {
  float best_g = std::numeric_limits<float>::infinity();
  GridIndex best_parent{};
  bool found = false;

  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      const GridIndex neighbor{index.x + dx, index.y + dy};
      const auto it = nodes.find(neighbor);
      if (it == nodes.end() || !it->second.closed) {
        continue;
      }
      const Point2 neighbor_point = toPoint(neighbor);
      const Point2 index_point = toPoint(index);
      if (config_.max_los_shortcut_m > 0.0 &&
          distance(neighbor_point, index_point) > config_.max_los_shortcut_m) {
        continue;
      }
      if (!los_.check(neighbor_point, index_point, metrics)) {
        continue;
      }
      const float candidate_g = it->second.g + edgeCost(neighbor, index);
      if (candidate_g < best_g) {
        best_g = candidate_g;
        best_parent = neighbor;
        found = true;
      }
    }
  }

  if (!found) {
    return false;
  }
  node.g = best_g;
  node.parent = best_parent;
  return true;
}

double pathLength(const std::vector<Point2>& path) {
  double length = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    length += distance(path[i - 1], path[i]);
  }
  return length;
}

bool validatePathCollisionFree(const std::vector<Point2>& path,
                               const LineOfSight& los, Metrics* metrics) {
  if (path.empty()) {
    return false;
  }
  for (size_t i = 1; i < path.size(); ++i) {
    if (!los.check(path[i - 1], path[i], metrics)) {
      return false;
    }
  }
  return true;
}

}  // namespace planner2d
