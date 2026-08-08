#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "planner2d/geometry.hpp"
#include "planner2d/line_of_sight.hpp"
#include "planner2d/metrics.hpp"
#include "planner2d/sparse_grid_map.hpp"

namespace planner2d {

struct PlanResult {
  bool found = false;
  bool collision_free = false;
  std::vector<Point2> path;
  std::vector<AABB2> search_cells;
  std::vector<AABB2> expanded_cells;
  std::vector<AABB2> path_node_cells;
  std::vector<AABB2> open_cells;
  std::vector<Point2> landmark_points;
};

struct LazyThetaGridConfig {
  double search_resolution_m = 1.0;
  uint64_t max_closed_nodes = 5000000;
  // Safety budget for very fine 5 cm fixed-grid baselines on 1,000,000 m^2 maps.
  // A value <= 0 disables the wall-clock budget.
  double max_query_ms = 10000.0;
  // Maximum distance for Theta-style shortcut visibility checks during search.
  // Longer edges are treated as not visible and fall back to local grid edges.
  // Final path validation still uses the full collision checker without this cap.
  double max_los_shortcut_m = 25.6;
};

class LazyThetaGridPlanner {
 public:
  LazyThetaGridPlanner(const SparseGridMap& map, LazyThetaGridConfig config);

  PlanResult plan(const Point2& start, const Point2& goal, Metrics* metrics);

 private:
  struct GridIndex {
    int32_t x = 0;
    int32_t y = 0;

    friend bool operator==(const GridIndex& lhs, const GridIndex& rhs) {
      return lhs.x == rhs.x && lhs.y == rhs.y;
    }
  };

  struct Node {
    float g = std::numeric_limits<float>::infinity();
    GridIndex parent{};
    bool closed = false;
    bool opened = false;
  };

  struct QueueItem {
    float f = 0.0f;
    GridIndex index{};

    friend bool operator>(const QueueItem& lhs, const QueueItem& rhs) {
      return lhs.f > rhs.f;
    }
  };

  struct GridHash {
    size_t operator()(const GridIndex& index) const {
      const uint64_t ux = static_cast<uint32_t>(index.x);
      const uint64_t uy = static_cast<uint32_t>(index.y);
      return static_cast<size_t>((ux << 32U) ^ uy);
    }
  };

  const SparseGridMap& map_;
  LineOfSight los_;
  LazyThetaGridConfig config_;

  [[nodiscard]] GridIndex toGrid(const Point2& point) const;
  [[nodiscard]] Point2 toPoint(const GridIndex& index) const;
  [[nodiscard]] bool isFreeGrid(const GridIndex& index) const;
  [[nodiscard]] bool inBounds(const GridIndex& index) const;
  [[nodiscard]] float heuristic(const GridIndex& a, const GridIndex& b) const;
  [[nodiscard]] float edgeCost(const GridIndex& a, const GridIndex& b) const;
  bool repairParent(const GridIndex& index, Node& node,
                    std::unordered_map<GridIndex, Node, GridHash>& nodes,
                    Metrics* metrics) const;
};

double pathLength(const std::vector<Point2>& path);
bool validatePathCollisionFree(const std::vector<Point2>& path,
                               const LineOfSight& los, Metrics* metrics);

}  // namespace planner2d
