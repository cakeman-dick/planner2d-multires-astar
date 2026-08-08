#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "planner2d/geometry.hpp"

namespace planner2d {

enum class CellState : uint8_t { Unknown = 0, Free = 1, Occupied = 2, Mixed = 3 };
struct MapNode { CellState state = CellState::Unknown; uint32_t first_child = 0; };
struct RectObstacle { AABB2 box; };
struct CircleObstacle { Point2 center; double radius = 0.0; };
struct MapLeafInfo { AABB2 box; CellState state = CellState::Unknown; int16_t height = 0; };

class SparseGridMap {
 public:
  SparseGridMap(double width_m, double height_m, double min_cell_width_m,
                double robot_radius_m);

  void addRectangle(double min_x, double min_y, double max_x, double max_y);
  void addCircle(double center_x, double center_y, double radius);
  void setBoundaryPolygon(std::vector<Point2> boundary);
  void loadObstaclePointCloudPly(const std::string& path,
                                 uint8_t ignored_class_id = 5);
  void loadWalkableMaskPgm(const std::string& path);
  void build();

  [[nodiscard]] bool isFreePoint(const Point2& point) const;
  [[nodiscard]] bool isFreeCell(int64_t cell_x, int64_t cell_y) const;
  [[nodiscard]] bool isFreeAabb(const AABB2& box) const;
  [[nodiscard]] bool segmentMayHitObstacle(const Point2& start,
                                           const Point2& goal,
                                           uint64_t* cells_visited = nullptr) const;
  [[nodiscard]] bool segmentMayHitObstacleHierarchical(
      const Point2& start, const Point2& goal,
      uint64_t* nodes_visited = nullptr) const;
  [[nodiscard]] Point2 cellCenter(int64_t cell_x, int64_t cell_y) const;
  [[nodiscard]] int64_t pointToCellX(double x) const;
  [[nodiscard]] int64_t pointToCellY(double y) const;

  [[nodiscard]] double width() const { return width_m_; }
  [[nodiscard]] double height() const { return height_m_; }
  [[nodiscard]] double area() const { return width_m_ * height_m_; }
  [[nodiscard]] double minCellWidth() const { return min_cell_width_m_; }
  [[nodiscard]] double robotRadius() const { return robot_radius_m_; }
  [[nodiscard]] int16_t rootHeight() const { return tile_height_; }
  [[nodiscard]] double tileWidth() const { return tile_width_m_; }
  [[nodiscard]] uint64_t tileCount() const;
  [[nodiscard]] uint64_t nodeCount() const { return occupied_cells_; }
  [[nodiscard]] uint64_t estimatedBytes() const;
  [[nodiscard]] uint64_t occupiedCellCount() const { return occupied_cells_; }
  [[nodiscard]] uint64_t rawPointCount() const { return raw_point_count_; }
  [[nodiscard]] std::vector<MapLeafInfo> collectLeaves() const;
  [[nodiscard]] std::vector<MapLeafInfo> collectOccupiedCellsInBox(
      const AABB2& box) const;

 private:
  double width_m_ = 0.0;
  double height_m_ = 0.0;
  double min_cell_width_m_ = 0.05;
  double robot_radius_m_ = 0.0;
  double tile_width_m_ = 25.6;
  int16_t tile_height_ = 9;
  int64_t cells_x_ = 0;
  int64_t cells_y_ = 0;
  int64_t tiles_x_ = 0;
  int64_t tiles_y_ = 0;
  uint64_t occupied_cells_ = 0;
  uint64_t raw_point_count_ = 0;
  std::vector<uint64_t> raw_bits_;
  std::vector<uint64_t> collision_bits_;
  struct BitLevel {
    int64_t width = 0;
    int64_t height = 0;
    std::vector<uint64_t> bits;
  };
  std::vector<BitLevel> occupancy_levels_;
  std::vector<Point2> boundary_;
  std::vector<RectObstacle> rectangles_;
  std::vector<CircleObstacle> circles_;

  [[nodiscard]] uint64_t linearIndex(int64_t x, int64_t y) const;
  [[nodiscard]] bool getBit(const std::vector<uint64_t>& bits,
                            int64_t x, int64_t y) const;
  void setBit(std::vector<uint64_t>& bits, int64_t x, int64_t y);
  [[nodiscard]] bool insideBoundary(const Point2& point) const;
  [[nodiscard]] bool rowHasOccupied(int64_t y, int64_t min_x,
                                    int64_t max_x) const;
  void buildOccupancyLevels();
  [[nodiscard]] bool hierarchicalRayNode(int level, int64_t x, int64_t y,
      const Point2& start, const Point2& goal, uint64_t* nodes_visited) const;
};

std::string toString(CellState state);

}  // namespace planner2d
