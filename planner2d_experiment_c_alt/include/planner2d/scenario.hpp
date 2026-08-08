#pragma once

#include <string>
#include <vector>

#include "planner2d/geometry.hpp"
#include "planner2d/lazy_theta_grid.hpp"
#include "planner2d/sparse_grid_map.hpp"

namespace planner2d {

struct Scenario {
  std::string name;
  double width_m = 0.0;
  double height_m = 0.0;
  double area_m2 = 0.0;
  double min_cell_width_m = 0.05;
  double robot_radius_m = 0.0;
  double search_resolution_m = 1.0;
  Point2 start;
  Point2 goal;
  std::vector<RectObstacle> rectangles;
  std::vector<CircleObstacle> circles;
  std::string pointcloud_ply_path;
  std::string boundary_csv_path;
  std::string walkable_mask_pgm_path;
  std::vector<std::vector<Point2>> query_regions;
};

std::vector<std::string> scenarioNames();
Scenario makeScenario(const std::string& name);
SparseGridMap buildMapFromScenario(const Scenario& scenario);
LazyThetaGridConfig plannerConfigFromScenario(const Scenario& scenario);

}  // namespace planner2d
