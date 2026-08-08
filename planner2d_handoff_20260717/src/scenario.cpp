#include "planner2d/scenario.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace planner2d {

std::vector<std::string> scenarioNames() {
  return {"golf_pointcloud_1000000m2", "comb_maze_1000m_narrow2m"};
}

Scenario makeScenario(const std::string& name) {
  if (name == "golf_pointcloud_1000000m2") {
    Scenario s;
    s.name = name;
    s.width_m = 1212.7491195042792;
    s.height_m = 1021.8237963809141;
    s.area_m2 = 1000000.0;
    s.min_cell_width_m = 0.05;
    s.robot_radius_m = 0.2;
    s.search_resolution_m = 0.05;
    s.start = Point2{250.0, 100.0};
    s.goal = Point2{1050.0, 850.0};
    s.pointcloud_ply_path = "data/golf_obstacle_pointcloud.ply";
    s.boundary_csv_path = "data/boundary_xy.csv";
    return s;
  }
  if (name == "comb_maze_1000m_narrow2m") {
    Scenario s;
    s.name = name;
    s.width_m = 1000.0;
    s.height_m = 1000.0;
    s.area_m2 = 1000000.0;
    s.min_cell_width_m = 0.05;
    s.robot_radius_m = 0.2;
    s.search_resolution_m = 0.05;
    // Final validation: travel from upper-right to lower-left.
    s.start = Point2{950.0, 950.0};
    s.goal = Point2{50.0, 50.0};

    for (int i = 0; i < 9; ++i) {
      const double x0 = 120.0 + static_cast<double>(i) * 90.0;
      const double x1 = x0 + 14.0;
      if (i == 4) {
        // Added 2 m narrow passage in the middle comb wall.
        // Raw opening: y in [739, 741]. With robot_radius=0.2 m, the effective
        // centerline clearance after obstacle inflation is 1.6 m.
        s.rectangles.push_back(RectObstacle{AABB2{x0, 0.0, x1, 739.0}});
        s.rectangles.push_back(RectObstacle{AABB2{x0, 741.0, x1, 1000.0}});
      } else if (i % 2 == 0) {
        s.rectangles.push_back(RectObstacle{AABB2{x0, 0.0, x1, 740.0}});
      } else {
        s.rectangles.push_back(RectObstacle{AABB2{x0, 260.0, x1, 1000.0}});
      }
    }
    return s;
  }

  throw std::invalid_argument("unknown scenario: " + name);
}

SparseGridMap buildMapFromScenario(const Scenario& scenario) {
  SparseGridMap map(scenario.width_m, scenario.height_m,
                    scenario.min_cell_width_m, scenario.robot_radius_m);
  if (!scenario.boundary_csv_path.empty()) {
    std::ifstream input(scenario.boundary_csv_path);
    if (!input) throw std::runtime_error("cannot open boundary: " + scenario.boundary_csv_path);
    std::string line;
    std::getline(input, line);
    std::vector<Point2> boundary;
    while (std::getline(input, line)) {
      for (char& character : line) if (character == ',') character = ' ';
      std::istringstream stream(line);
      Point2 point;
      if (stream >> point.x >> point.y) boundary.push_back(point);
    }
    map.setBoundaryPolygon(std::move(boundary));
  }
  if (!scenario.pointcloud_ply_path.empty()) {
    map.loadObstaclePointCloudPly(scenario.pointcloud_ply_path);
  }
  for (const RectObstacle& rect : scenario.rectangles) {
    map.addRectangle(rect.box.min_x, rect.box.min_y, rect.box.max_x,
                     rect.box.max_y);
  }
  for (const CircleObstacle& circle : scenario.circles) {
    map.addCircle(circle.center.x, circle.center.y, circle.radius);
  }
  map.build();
  return map;
}

LazyThetaGridConfig plannerConfigFromScenario(const Scenario& scenario) {
  LazyThetaGridConfig config;
  config.search_resolution_m = scenario.search_resolution_m;
  config.max_query_ms = 5000.0;
  config.max_closed_nodes = 2000000;
  return config;
}

}  // namespace planner2d
