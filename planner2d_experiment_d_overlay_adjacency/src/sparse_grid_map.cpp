#include "planner2d/sparse_grid_map.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace planner2d {

SparseGridMap::SparseGridMap(double width_m, double height_m,
                             double min_cell_width_m, double robot_radius_m)
    : width_m_(width_m), height_m_(height_m),
      min_cell_width_m_(min_cell_width_m), robot_radius_m_(robot_radius_m) {
  if (width_m <= 0.0 || height_m <= 0.0 || min_cell_width_m <= 0.0) {
    throw std::invalid_argument("invalid map dimensions or resolution");
  }
  tile_width_m_ = min_cell_width_m_ * static_cast<double>(int64_t{1} << tile_height_);
  cells_x_ = static_cast<int64_t>(std::ceil(width_m_ / min_cell_width_m_));
  cells_y_ = static_cast<int64_t>(std::ceil(height_m_ / min_cell_width_m_));
  tiles_x_ = static_cast<int64_t>(std::ceil(width_m_ / tile_width_m_));
  tiles_y_ = static_cast<int64_t>(std::ceil(height_m_ / tile_width_m_));
  const uint64_t words = (static_cast<uint64_t>(cells_x_) * cells_y_ + 63U) / 64U;
  raw_bits_.assign(words, 0U);
}

uint64_t SparseGridMap::linearIndex(int64_t x, int64_t y) const {
  return static_cast<uint64_t>(y) * static_cast<uint64_t>(cells_x_) +
         static_cast<uint64_t>(x);
}

bool SparseGridMap::getBit(const std::vector<uint64_t>& bits,
                           int64_t x, int64_t y) const {
  if (x < 0 || y < 0 || x >= cells_x_ || y >= cells_y_) return true;
  const uint64_t index = linearIndex(x, y);
  return ((bits[index >> 6U] >> (index & 63U)) & 1U) != 0U;
}

void SparseGridMap::setBit(std::vector<uint64_t>& bits, int64_t x, int64_t y) {
  if (x < 0 || y < 0 || x >= cells_x_ || y >= cells_y_) return;
  const uint64_t index = linearIndex(x, y);
  bits[index >> 6U] |= uint64_t{1} << (index & 63U);
}

void SparseGridMap::addRectangle(double min_x, double min_y, double max_x,
                                 double max_y) {
  rectangles_.push_back(RectObstacle{AABB2{std::min(min_x, max_x),
      std::min(min_y, max_y), std::max(min_x, max_x), std::max(min_y, max_y)}});
}

void SparseGridMap::addCircle(double center_x, double center_y, double radius) {
  circles_.push_back(CircleObstacle{Point2{center_x, center_y}, radius});
}

void SparseGridMap::setBoundaryPolygon(std::vector<Point2> boundary) {
  boundary_ = std::move(boundary);
}

void SparseGridMap::loadObstaclePointCloudPly(const std::string& path,
                                              uint8_t ignored_class_id) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot open point cloud: " + path);
  std::string line;
  uint64_t vertex_count = 0;
  bool binary_little_endian = false;
  while (std::getline(input, line)) {
    if (line == "format binary_little_endian 1.0") binary_little_endian = true;
    if (line.rfind("element vertex ", 0) == 0) vertex_count = std::stoull(line.substr(15));
    if (line == "end_header") break;
  }
  if (!binary_little_endian || vertex_count == 0) {
    throw std::runtime_error("unsupported PLY format");
  }
  raw_point_count_ = vertex_count;
  for (uint64_t i = 0; i < vertex_count; ++i) {
    float xyz[3];
    uint8_t attributes[4];
    input.read(reinterpret_cast<char*>(xyz), sizeof(xyz));
    input.read(reinterpret_cast<char*>(attributes), sizeof(attributes));
    if (!input) throw std::runtime_error("truncated point cloud");
    if (attributes[3] == ignored_class_id) continue;
    setBit(raw_bits_, pointToCellX(xyz[0]), pointToCellY(xyz[1]));
  }
}

void SparseGridMap::loadWalkableMaskPgm(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot open walkable mask: " + path);
  std::string magic;
  int64_t width = 0, height = 0, max_value = 0;
  input >> magic >> width >> height >> max_value;
  input.get();
  if (magic != "P5" || width != cells_x_ || height != cells_y_ || max_value != 255) {
    throw std::runtime_error("walkable mask dimensions or format mismatch");
  }
  std::vector<uint8_t> row(static_cast<size_t>(width));
  for (int64_t image_y = 0; image_y < height; ++image_y) {
    input.read(reinterpret_cast<char*>(row.data()), row.size());
    if (!input) throw std::runtime_error("truncated walkable mask");
    const int64_t world_y = height - 1 - image_y;
    for (int64_t x = 0; x < width; ++x) {
      if (row[static_cast<size_t>(x)] == 0) setBit(raw_bits_, x, world_y);
    }
  }
}

bool SparseGridMap::insideBoundary(const Point2& point) const {
  if (boundary_.empty()) return 0.0 <= point.x && point.x < width_m_ &&
                                0.0 <= point.y && point.y < height_m_;
  bool inside = false;
  for (size_t i = 0, j = boundary_.size() - 1; i < boundary_.size(); j = i++) {
    const Point2& a = boundary_[i];
    const Point2& b = boundary_[j];
    if (((a.y > point.y) != (b.y > point.y)) &&
        point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

void SparseGridMap::build() {
  collision_bits_.assign(raw_bits_.size(), 0U);
  const int radius_cells = static_cast<int>(std::ceil(robot_radius_m_ / min_cell_width_m_));
  std::vector<std::pair<int, int>> disk;
  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      if (dx * dx + dy * dy <= radius_cells * radius_cells) disk.emplace_back(dx, dy);
    }
  }
  for (int64_t y = 0; y < cells_y_; ++y) {
    for (int64_t x = 0; x < cells_x_; ++x) {
      const Point2 center = cellCenter(x, y);
      if (!insideBoundary(center)) {
        setBit(collision_bits_, x, y);
        continue;
      }
      if (!getBit(raw_bits_, x, y)) continue;
      for (const auto& offset : disk) setBit(collision_bits_, x + offset.first, y + offset.second);
    }
  }
  raw_bits_.clear();
  raw_bits_.shrink_to_fit();
  occupied_cells_ = 0;
  for (uint64_t word : collision_bits_) {
#if defined(__GNUC__) || defined(__clang__)
    occupied_cells_ += static_cast<uint64_t>(__builtin_popcountll(word));
#else
    occupied_cells_ += std::bitset<64>(word).count();
#endif
  }
  buildOccupancyLevels();
}

void SparseGridMap::buildOccupancyLevels() {
  occupancy_levels_.clear();
  occupancy_levels_.push_back(BitLevel{cells_x_, cells_y_, std::move(collision_bits_)});
  while (occupancy_levels_.back().width > 1 || occupancy_levels_.back().height > 1) {
    const BitLevel& previous = occupancy_levels_.back();
    BitLevel next;
    next.width = (previous.width + 1) / 2;
    next.height = (previous.height + 1) / 2;
    next.bits.assign((static_cast<uint64_t>(next.width) * next.height + 63U) / 64U, 0U);
    auto previous_get = [&](int64_t x, int64_t y) {
      if (x < 0 || y < 0 || x >= previous.width || y >= previous.height) return true;
      const uint64_t index = static_cast<uint64_t>(y) * previous.width + x;
      return ((previous.bits[index >> 6U] >> (index & 63U)) & 1U) != 0U;
    };
    for (int64_t y = 0; y < next.height; ++y) {
      for (int64_t x = 0; x < next.width; ++x) {
        if (!previous_get(x * 2, y * 2) && !previous_get(x * 2 + 1, y * 2) &&
            !previous_get(x * 2, y * 2 + 1) && !previous_get(x * 2 + 1, y * 2 + 1)) continue;
        const uint64_t index = static_cast<uint64_t>(y) * next.width + x;
        next.bits[index >> 6U] |= uint64_t{1} << (index & 63U);
      }
    }
    occupancy_levels_.push_back(std::move(next));
  }
}

bool SparseGridMap::isFreePoint(const Point2& point) const {
  if (point.x < 0.0 || point.y < 0.0 || point.x >= width_m_ || point.y >= height_m_ || occupancy_levels_.empty()) return false;
  return !getBit(occupancy_levels_.front().bits, pointToCellX(point.x), pointToCellY(point.y));
}

bool SparseGridMap::isFreeCell(int64_t x, int64_t y) const {
  return !getBit(occupancy_levels_.front().bits, x, y);
}

bool SparseGridMap::rowHasOccupied(int64_t y, int64_t min_x, int64_t max_x) const {
  for (int64_t x = min_x; x <= max_x; ++x) if (getBit(occupancy_levels_.front().bits, x, y)) return true;
  return false;
}

bool SparseGridMap::isFreeAabb(const AABB2& box) const {
  const int64_t min_x = std::max<int64_t>(0, pointToCellX(box.min_x));
  const int64_t min_y = std::max<int64_t>(0, pointToCellY(box.min_y));
  const int64_t max_x = std::min<int64_t>(cells_x_ - 1, pointToCellX(std::nextafter(box.max_x, box.min_x)));
  const int64_t max_y = std::min<int64_t>(cells_y_ - 1, pointToCellY(std::nextafter(box.max_y, box.min_y)));
  const int64_t cell_width = max_x - min_x + 1;
  const int64_t cell_height = max_y - min_y + 1;
  if (cell_width == cell_height && cell_width > 0 &&
      (cell_width & (cell_width - 1)) == 0 && min_x % cell_width == 0 &&
      min_y % cell_width == 0) {
    int level = 0;
    for (int64_t side = cell_width; side > 1; side >>= 1) ++level;
    if (level < static_cast<int>(occupancy_levels_.size())) {
      const BitLevel& occupancy_level = occupancy_levels_[static_cast<size_t>(level)];
      const int64_t x = min_x / cell_width, y = min_y / cell_width;
      if (x >= 0 && y >= 0 && x < occupancy_level.width && y < occupancy_level.height) {
        const uint64_t index = static_cast<uint64_t>(y) * occupancy_level.width + x;
        return ((occupancy_level.bits[index >> 6U] >> (index & 63U)) & 1U) == 0U;
      }
    }
  }
  for (int64_t y = min_y; y <= max_y; ++y) if (rowHasOccupied(y, min_x, max_x)) return false;
  return true;
}

bool SparseGridMap::segmentMayHitObstacle(const Point2& start, const Point2& goal,
                                          uint64_t* cells_visited) const {
  int64_t x = pointToCellX(start.x), y = pointToCellY(start.y);
  const int64_t end_x = pointToCellX(goal.x), end_y = pointToCellY(goal.y);
  const double dx = goal.x - start.x, dy = goal.y - start.y;
  const int step_x = (dx > 0.0) - (dx < 0.0), step_y = (dy > 0.0) - (dy < 0.0);
  const double inf = std::numeric_limits<double>::infinity();
  const double delta_x = step_x ? min_cell_width_m_ / std::abs(dx) : inf;
  const double delta_y = step_y ? min_cell_width_m_ / std::abs(dy) : inf;
  double max_x = step_x > 0 ? (((x + 1) * min_cell_width_m_ - start.x) / dx) :
                 (step_x < 0 ? ((x * min_cell_width_m_ - start.x) / dx) : inf);
  double max_y = step_y > 0 ? (((y + 1) * min_cell_width_m_ - start.y) / dy) :
                 (step_y < 0 ? ((y * min_cell_width_m_ - start.y) / dy) : inf);
  for (;;) {
    if (cells_visited) ++*cells_visited;
    if (getBit(occupancy_levels_.front().bits, x, y)) return true;
    if (x == end_x && y == end_y) return false;
    constexpr double tie_epsilon = 1e-12;
    const double next_crossing = std::min(max_x, max_y);
    if (next_crossing > 1.0 + tie_epsilon) return false;
    if (max_x < max_y - tie_epsilon) {
      x += step_x;
      max_x += delta_x;
    } else if (max_y < max_x - tie_epsilon) {
      y += step_y;
      max_y += delta_y;
    } else {
      if (step_x != 0) {
        if (cells_visited) ++*cells_visited;
        if (getBit(occupancy_levels_.front().bits, x + step_x, y)) return true;
      }
      if (step_y != 0) {
        if (cells_visited) ++*cells_visited;
        if (getBit(occupancy_levels_.front().bits, x, y + step_y)) return true;
      }
      x += step_x;
      y += step_y;
      max_x += delta_x;
      max_y += delta_y;
    }
  }
}

namespace {
bool segmentIntersectsClosedBox(const Point2& start, const Point2& goal,
                                double min_x, double min_y,
                                double max_x, double max_y) {
  constexpr double boundary_epsilon = 1e-10;
  min_x -= boundary_epsilon;
  min_y -= boundary_epsilon;
  max_x += boundary_epsilon;
  max_y += boundary_epsilon;
  double t_min = 0.0;
  double t_max = 1.0;
  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double p[4] = {-dx, dx, -dy, dy};
  const double q[4] = {start.x - min_x, max_x - start.x,
                       start.y - min_y, max_y - start.y};
  for (int i = 0; i < 4; ++i) {
    if (std::abs(p[i]) <= 1e-15) {
      if (q[i] < 0.0) return false;
      continue;
    }
    const double ratio = q[i] / p[i];
    if (p[i] < 0.0) t_min = std::max(t_min, ratio);
    else t_max = std::min(t_max, ratio);
    if (t_min > t_max + boundary_epsilon) return false;
  }
  return true;
}
}  // namespace

bool SparseGridMap::hierarchicalRayNode(
    int level, int64_t x, int64_t y, const Point2& start,
    const Point2& goal, uint64_t* nodes_visited) const {
  if (nodes_visited) ++*nodes_visited;
  const BitLevel& occupancy_level = occupancy_levels_[static_cast<size_t>(level)];
  if (x < 0 || y < 0 || x >= occupancy_level.width ||
      y >= occupancy_level.height) return true;
  const uint64_t index = static_cast<uint64_t>(y) * occupancy_level.width + x;
  const bool contains_occupied =
      ((occupancy_level.bits[index >> 6U] >> (index & 63U)) & 1U) != 0U;
  if (!contains_occupied) return false;
  if (level == 0) return true;

  const double child_width = min_cell_width_m_ *
      static_cast<double>(int64_t{1} << (level - 1));
  for (int child_y = 0; child_y < 2; ++child_y) {
    for (int child_x = 0; child_x < 2; ++child_x) {
      const int64_t cx = x * 2 + child_x;
      const int64_t cy = y * 2 + child_y;
      const double min_x = cx * child_width;
      const double min_y = cy * child_width;
      if (!segmentIntersectsClosedBox(start, goal, min_x, min_y,
                                      min_x + child_width,
                                      min_y + child_width)) continue;
      if (hierarchicalRayNode(level - 1, cx, cy, start, goal,
                              nodes_visited)) return true;
    }
  }
  return false;
}

bool SparseGridMap::segmentMayHitObstacleHierarchical(
    const Point2& start, const Point2& goal, uint64_t* nodes_visited) const {
  if (occupancy_levels_.empty()) return true;
  const int root_level = static_cast<int>(occupancy_levels_.size()) - 1;
  return hierarchicalRayNode(root_level, 0, 0, start, goal, nodes_visited);
}

Point2 SparseGridMap::cellCenter(int64_t x, int64_t y) const {
  return Point2{(x + 0.5) * min_cell_width_m_, (y + 0.5) * min_cell_width_m_};
}
int64_t SparseGridMap::pointToCellX(double x) const { return floorToInt(x / min_cell_width_m_); }
int64_t SparseGridMap::pointToCellY(double y) const { return floorToInt(y / min_cell_width_m_); }
uint64_t SparseGridMap::tileCount() const { return static_cast<uint64_t>(tiles_x_) * tiles_y_; }
uint64_t SparseGridMap::estimatedBytes() const {
  uint64_t bytes = 0;
  for (const BitLevel& level : occupancy_levels_) bytes += level.bits.capacity() * sizeof(uint64_t);
  return bytes + boundary_.capacity() * sizeof(Point2) +
         rectangles_.capacity() * sizeof(RectObstacle) + circles_.capacity() * sizeof(CircleObstacle);
}

std::vector<MapLeafInfo> SparseGridMap::collectLeaves() const {
  constexpr double display_cell = 2.0;
  const int64_t stride = static_cast<int64_t>(std::llround(display_cell / min_cell_width_m_));
  std::vector<MapLeafInfo> leaves;
  for (int64_t y = 0; y < cells_y_; y += stride) {
    for (int64_t x = 0; x < cells_x_; x += stride) {
      const int64_t max_x = std::min(cells_x_ - 1, x + stride - 1);
      const int64_t max_y = std::min(cells_y_ - 1, y + stride - 1);
      bool occupied = false;
      for (int64_t row = y; row <= max_y && !occupied; ++row) occupied = rowHasOccupied(row, x, max_x);
      if (occupied) leaves.push_back(MapLeafInfo{AABB2{x * min_cell_width_m_, y * min_cell_width_m_,
          (max_x + 1) * min_cell_width_m_, (max_y + 1) * min_cell_width_m_}, CellState::Occupied, 0});
    }
  }
  return leaves;
}

std::vector<MapLeafInfo> SparseGridMap::collectOccupiedCellsInBox(
    const AABB2& box) const {
  const int64_t min_x = std::max<int64_t>(0, pointToCellX(box.min_x));
  const int64_t min_y = std::max<int64_t>(0, pointToCellY(box.min_y));
  const int64_t max_x = std::min<int64_t>(cells_x_ - 1,
      pointToCellX(std::nextafter(box.max_x, box.min_x)));
  const int64_t max_y = std::min<int64_t>(cells_y_ - 1,
      pointToCellY(std::nextafter(box.max_y, box.min_y)));
  std::vector<MapLeafInfo> cells;
  for (int64_t y = min_y; y <= max_y; ++y) {
    for (int64_t x = min_x; x <= max_x; ++x) {
      if (!getBit(occupancy_levels_.front().bits, x, y)) continue;
      cells.push_back(MapLeafInfo{AABB2{x * min_cell_width_m_, y * min_cell_width_m_,
          (x + 1) * min_cell_width_m_, (y + 1) * min_cell_width_m_},
          CellState::Occupied, 0});
    }
  }
  return cells;
}

std::string toString(CellState state) {
  switch (state) {
    case CellState::Unknown: return "Unknown";
    case CellState::Free: return "Free";
    case CellState::Occupied: return "Occupied";
    case CellState::Mixed: return "Mixed";
  }
  return "Unknown";
}

}  // namespace planner2d
