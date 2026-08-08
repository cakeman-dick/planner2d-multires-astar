#pragma once

#include "planner2d/geometry.hpp"
#include "planner2d/metrics.hpp"
#include "planner2d/sparse_grid_map.hpp"

namespace planner2d {

class LineOfSight {
 public:
  explicit LineOfSight(const SparseGridMap& map) : map_(map) {}

  [[nodiscard]] bool check(const Point2& start, const Point2& goal,
                           Metrics* metrics) const;
  [[nodiscard]] bool checkHierarchical(const Point2& start,
                                       const Point2& goal,
                                       Metrics* metrics) const;

 private:
  const SparseGridMap& map_;
};

}  // namespace planner2d
