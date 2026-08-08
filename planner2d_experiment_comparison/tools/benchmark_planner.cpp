#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "planner2d/metrics.hpp"
#include "planner2d/multi_resolution_theta.hpp"
#include "planner2d/scenario.hpp"

namespace {

std::vector<std::pair<planner2d::Point2, planner2d::Point2>> randomQueries(
    const planner2d::SparseGridMap& map,
    const planner2d::Scenario& scenario, size_t count) {
  std::mt19937_64 rng(20260714);
  std::uniform_real_distribution<double> x(0.0, map.width());
  std::uniform_real_distribution<double> y(0.0, map.height());
  std::vector<planner2d::Point2> free_points;
  while (free_points.size() < count * 2U) {
    const planner2d::Point2 point{x(rng), y(rng)};
    bool in_query_region = scenario.query_regions.empty();
    for (const auto& polygon : scenario.query_regions) {
      bool inside = false;
      for (size_t i = 0, j = polygon.size() - 1; i < polygon.size();
           j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        if (((a.y > point.y) != (b.y > point.y)) &&
            point.x < (b.x - a.x) * (point.y - a.y) /
                              (b.y - a.y) +
                          a.x) {
          inside = !inside;
        }
      }
      if (inside) {
        in_query_region = true;
        break;
      }
    }
    if (in_query_region && map.isFreePoint(point)) {
      free_points.push_back(point);
    }
  }

  std::vector<std::pair<planner2d::Point2, planner2d::Point2>> queries;
  queries.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    queries.push_back({free_points[2U * i], free_points[2U * i + 1U]});
  }
  return queries;
}

std::string queryName(size_t index) {
  if (index == 0U) return "difficult";
  std::ostringstream name;
  name << "random_" << std::setw(2) << std::setfill('0') << index;
  return name.str();
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: benchmark_planner OUTPUT.csv VARIANT [warmups] "
                 "[repetitions]\n";
    return 2;
  }
  const std::filesystem::path output = argv[1];
  const std::string variant = argv[2];
  const int warmups = argc > 3 ? std::max(0, std::stoi(argv[3])) : 5;
  const int repetitions = argc > 4 ? std::max(1, std::stoi(argv[4])) : 30;

  const planner2d::Scenario scenario =
      planner2d::makeScenario("golf_real_540x290m");
  const double map_start = planner2d::nowMs();
  planner2d::SparseGridMap map = planner2d::buildMapFromScenario(scenario);
  const double map_build_ms = planner2d::nowMs() - map_start;
  const auto config =
      planner2d::multiResolutionConfigForScenario(scenario.search_resolution_m);
  planner2d::MultiResolutionThetaPlanner planner(map, config);
  planner2d::Metrics preparation;
  planner.prepare(&preparation);

  auto random = randomQueries(map, scenario, 30);
  std::vector<std::pair<planner2d::Point2, planner2d::Point2>> queries;
  queries.reserve(31);
  queries.push_back({scenario.start, scenario.goal});
  queries.insert(queries.end(), random.begin(), random.end());

  for (int warmup = 0; warmup < warmups; ++warmup) {
    for (const auto& query : queries) {
      planner2d::Metrics metrics;
      const auto result = planner.plan(query.first, query.second, &metrics);
      if (!result.found || !result.collision_free) {
        std::cerr << "warmup failed\n";
        return 3;
      }
    }
  }

  std::ofstream csv(output);
  csv << "variant,repetition,query_index,query_id,start_x,start_y,goal_x,goal_y,"
         "query_ms,query_cpu_ms,closed_nodes,open_pushes,open_pops,max_queue_size,"
         "path_length_m,path_waypoints,path_found,collision_free,map_build_ms,"
         "prepare_ms,peak_memory_mb\n";
  csv << std::fixed << std::setprecision(6);
  for (int repetition = 0; repetition < repetitions; ++repetition) {
    for (size_t query_index = 0; query_index < queries.size(); ++query_index) {
      planner2d::Metrics metrics;
      const auto& query = queries[query_index];
      const auto result = planner.plan(query.first, query.second, &metrics);
      csv << variant << ',' << repetition << ',' << query_index << ','
          << queryName(query_index) << ',' << query.first.x << ','
          << query.first.y << ',' << query.second.x << ',' << query.second.y
          << ',' << metrics.query_ms << ',' << metrics.query_cpu_ms << ','
          << metrics.closed_nodes << ',' << metrics.open_pushes << ','
          << metrics.open_pops << ',' << metrics.max_queue_size << ','
          << metrics.path_length_m << ',' << metrics.path_waypoints << ','
          << (result.found ? 1 : 0) << ','
          << (result.collision_free ? 1 : 0) << ',' << map_build_ms << ','
          << preparation.seed_ms << ',' << planner2d::peakMemoryMb() << '\n';
      if (!result.found || !result.collision_free) {
        std::cerr << variant << ' ' << queryName(query_index)
                  << " failed\n";
        return 4;
      }
    }
    std::cerr << variant << " repetition " << (repetition + 1) << '/'
              << repetitions << '\n';
  }
}
