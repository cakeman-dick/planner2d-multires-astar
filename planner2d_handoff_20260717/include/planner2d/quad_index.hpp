#pragma once

#include <cstdint>

namespace planner2d {

struct QuadIndex {
  int16_t height = 0;
  int32_t x = 0;
  int32_t y = 0;

  friend bool operator==(const QuadIndex& lhs, const QuadIndex& rhs) {
    return lhs.height == rhs.height && lhs.x == rhs.x && lhs.y == rhs.y;
  }
};

inline double cellWidth(double min_cell_width, int16_t height) {
  return min_cell_width * static_cast<double>(int64_t{1} << height);
}

inline QuadIndex parentIndex(const QuadIndex& index) {
  return QuadIndex{static_cast<int16_t>(index.height + 1), index.x >> 1,
                   index.y >> 1};
}

inline QuadIndex childIndex(const QuadIndex& index, int child) {
  return QuadIndex{static_cast<int16_t>(index.height - 1),
                   index.x * 2 + (child & 1),
                   index.y * 2 + ((child >> 1) & 1)};
}

}  // namespace planner2d
