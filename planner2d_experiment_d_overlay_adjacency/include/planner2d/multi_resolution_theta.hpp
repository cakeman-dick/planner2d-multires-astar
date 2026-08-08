#pragma once

#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "planner2d/geometry.hpp"
#include "planner2d/lazy_theta_grid.hpp"
#include "planner2d/line_of_sight.hpp"
#include "planner2d/metrics.hpp"
#include "planner2d/sparse_grid_map.hpp"

namespace planner2d {

struct MultiResolutionThetaConfig {
  double min_search_resolution_m = 0.05;
  double max_search_cell_width_m = 25.6;
  double obstacle_refine_resolution_m = 0.05;
  double epsilon = 1e-5;
  uint64_t max_closed_nodes = 5000000;
  // Safety budget in milliseconds; <= 0 disables it.
  double max_query_ms = 60000.0;
  // Maximum distance for Theta-style shortcut visibility checks during search.
  // Longer shortcut candidates are treated as unavailable; final validation is uncapped.
  double max_los_shortcut_m = 25.6;
  bool use_lazy_los = false;
  bool use_hierarchical_search_los = false;
  bool use_search_los_cache = false;
};

class MultiResolutionThetaPlanner {
 public:
  MultiResolutionThetaPlanner(const SparseGridMap& map,
                              MultiResolutionThetaConfig config);

  // Builds the persistent 0.05 m minimum-resolution multires search graph once.
  // Query-time plan() reuses this graph and only creates a small temporary
  // endpoint overlay for start/goal localization.
  void prepare(Metrics* metrics);
  [[nodiscard]] bool prepared() const { return prepared_; }

  PlanResult plan(const Point2& start, const Point2& goal, Metrics* metrics,
                  bool profile_diagnostics = false);

 private:
  static constexpr uint32_t kInvalidCell =
      std::numeric_limits<uint32_t>::max();

  struct SearchCell {
    AABB2 box;
    Point2 center;
    double width = 0.0;
    float g = std::numeric_limits<float>::infinity();
    uint32_t predecessor = kInvalidCell;
    bool opened = false;
    bool closed = false;
    bool temporary = false;
    bool exact_endpoint = false;
    uint32_t last_query_id = 0;
  };

  struct QueueItem {
    float f = 0.0f;
    uint32_t cell_id = kInvalidCell;

    friend bool operator>(const QueueItem& lhs, const QueueItem& rhs) {
      return lhs.f > rhs.f;
    }
  };

  const SparseGridMap& map_;
  LineOfSight los_;
  MultiResolutionThetaConfig config_;
  std::vector<SearchCell> cells_;
  std::unordered_map<int64_t, std::vector<uint32_t>> bins_;
  std::vector<std::vector<uint32_t>> adjacency_;
  // One byte per directed static adjacency record: 1 = free, 0 = blocked.
  // Dynamic endpoint-overlay edges are deliberately not represented here.
  std::vector<std::vector<uint8_t>> adjacency_edge_free_;
  uint32_t base_cell_count_ = 0;
  bool prepared_ = false;
  uint32_t query_id_ = 0;
  mutable uint64_t adjacency_candidate_checks_ = 0;

  std::vector<uint32_t> temp_cell_ids_;
  std::unordered_set<uint32_t> inactive_base_cells_;
  std::vector<std::vector<uint32_t>> temp_overlay_adjacency_;
  std::unordered_map<uint32_t, std::vector<uint32_t>>
      base_overlay_adjacency_;
  mutable uint64_t overlay_query_scan_tests_avoided_ = 0;

  void prepareBaseSearchCells(Metrics* metrics);
  void recordMemoryMetrics(Metrics* metrics, size_t result_search_cells_size = 0, size_t open_queue_size = 0) const;
  void buildBaseCellRecursive(const AABB2& box, Metrics* metrics);
  void addSearchCell(const AABB2& box, bool temporary = false,
                     bool exact_endpoint = false);
  void buildSpatialBins();
  void buildBaseAdjacency();
  void buildStaticEdgeCache(Metrics* metrics);

  void touchCell(uint32_t cell_id);
  void clearQueryOverlay();
  uint32_t addTemporaryCell(const AABB2& box, bool exact_endpoint = false);
  uint32_t createEndpointOverlay(const Point2& point, Metrics* metrics);
  void buildQueryOverlayAdjacency(Metrics* metrics);
  void buildEndpointPatchRecursive(const AABB2& box, const Point2& point,
                                   std::vector<uint32_t>& patch_ids,
                                   Metrics* metrics);

  // A search cell is considered representable if simple conservative probes
  // show that its interior is free enough for using the cell center as a node.
  // Occupancy remains delegated to SparseGridMap and LineOfSight.
  [[nodiscard]] bool canRepresentAsFreeCell(const AABB2& box) const;
  [[nodiscard]] int64_t binKey(int64_t x, int64_t y) const;
  [[nodiscard]] uint32_t findBaseCellContaining(const Point2& point) const;
  [[nodiscard]] std::vector<uint32_t> baseNeighborCells(uint32_t cell_id) const;
  void queryNeighborCells(uint32_t cell_id,
                          std::vector<uint32_t>& neighbors,
                          std::vector<uint8_t>* edge_states = nullptr) const;
  [[nodiscard]] std::vector<uint32_t> activeBaseCellsAdjacentTo(
      const AABB2& box, uint64_t* geometric_tests = nullptr) const;
  [[nodiscard]] bool areAdjacent(const AABB2& a, const AABB2& b) const;
  [[nodiscard]] bool isActive(uint32_t cell_id) const;
  [[nodiscard]] float edgeCost(uint32_t a, uint32_t b) const;
  [[nodiscard]] float heuristicToPoint(uint32_t a, const Point2& goal) const;
  [[nodiscard]] Point2 clampedCenter(const AABB2& box) const;
};

MultiResolutionThetaConfig multiResolutionConfigForScenario(
    double scenario_search_resolution_m);

}  // namespace planner2d
