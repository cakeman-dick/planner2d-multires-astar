#include "planner2d/line_of_sight.hpp"

namespace planner2d {

bool LineOfSight::check(const Point2& start, const Point2& goal,
                        Metrics* metrics) const {
  if (metrics) {
    ++metrics->los_calls;
  }

  if (metrics) {
    ++metrics->los_cells_visited;
  }
  if (!map_.isFreePoint(start)) {
    if (metrics) {
      ++metrics->los_blocked;
    }
    return false;
  }

  if (metrics) {
    ++metrics->los_cells_visited;
  }
  if (!map_.isFreePoint(goal)) {
    if (metrics) {
      ++metrics->los_blocked;
    }
    return false;
  }

  uint64_t dda_cells = 0;
  if (map_.segmentMayHitObstacle(start, goal, &dda_cells)) {
    if (metrics) {
      metrics->los_cells_visited += dda_cells;
    }
    if (metrics) {
      ++metrics->los_blocked;
    }
    return false;
  }
  if (metrics) {
    metrics->los_cells_visited += dda_cells;
  }
  return true;
}

bool LineOfSight::checkHierarchical(const Point2& start, const Point2& goal,
                                    Metrics* metrics) const {
  if (metrics) ++metrics->los_calls;
  if (!map_.isFreePoint(start) || !map_.isFreePoint(goal)) {
    if (metrics) ++metrics->los_blocked;
    return false;
  }
  uint64_t hierarchy_nodes = 0;
  const bool blocked = map_.segmentMayHitObstacleHierarchical(
      start, goal, &hierarchy_nodes);
  if (metrics) {
    metrics->los_hierarchy_nodes_visited += hierarchy_nodes;
    if (blocked) ++metrics->los_blocked;
  }
  return !blocked;
}

}  // namespace planner2d
