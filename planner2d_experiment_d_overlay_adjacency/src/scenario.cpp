#include "planner2d/scenario.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace planner2d {

std::vector<std::string> scenarioNames() {
  return {"golf_real_540x290m", "comb_maze_1000m_narrow2m"};
}

Scenario makeScenario(const std::string& name) {
  if (name == "golf_real_540x290m" || name == "golf_pointcloud_1000000m2") {
    Scenario s;
    s.name = name;
    s.width_m = 540.0;
    s.height_m = 290.0;
    s.area_m2 = 540.0 * 290.0;
    s.min_cell_width_m = 0.05;
    s.robot_radius_m = 0.2;
    s.search_resolution_m = 0.05;
    s.start = Point2{34.444, 253.442};
    s.goal = Point2{401.313, 66.242};
    s.pointcloud_ply_path = "../planner2d_handoff_20260717/data/golf_obstacle_pointcloud_real2.ply";
    s.boundary_csv_path = "../planner2d_handoff_20260717/data/boundary_xy_real2.csv";
    s.walkable_mask_pgm_path = "../planner2d_handoff_20260717/data/golf_walkable_mask_real2.pgm";
    s.query_regions = {
        {{0,263},{58,258},{91,242},{108,215},{114,180},{118,143},{130,112},{126,79},{112,48},{91,22},{64,7},{37,13},{20,37},{25,71},{38,105},{43,139},{34,177},{17,209}},
        {{165,286},{190,287},{208,268},{215,234},{213,196},{205,162},{207,132},{226,108},{254,101},{276,112},{290,139},{294,174},{289,216},{278,255},{250,283},{218,290}},
        {{100,84},{129,67},{158,54},{186,55},{215,73},{241,93},{270,104},{302,98},{338,80},{377,61},{421,43},{468,25},{514,7},{540,3},{540,30},{507,46},{471,61},{431,80},{391,100},{349,119},{308,137},{269,141},{231,129},{194,112},{158,101},{126,96}},
    };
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
  if (!scenario.walkable_mask_pgm_path.empty()) {
    map.loadWalkableMaskPgm(scenario.walkable_mask_pgm_path);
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
