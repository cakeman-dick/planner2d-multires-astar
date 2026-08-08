#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace planner2d {

struct Point2 {
  double x = 0.0;
  double y = 0.0;
};

struct AABB2 {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;

  [[nodiscard]] double width() const { return max_x - min_x; }
  [[nodiscard]] double height() const { return max_y - min_y; }

  [[nodiscard]] bool contains(const Point2& p) const {
    return min_x <= p.x && p.x <= max_x && min_y <= p.y && p.y <= max_y;
  }

  [[nodiscard]] bool contains(const AABB2& other) const {
    return min_x <= other.min_x && other.max_x <= max_x &&
           min_y <= other.min_y && other.max_y <= max_y;
  }

  [[nodiscard]] bool intersects(const AABB2& other) const {
    return !(other.max_x < min_x || max_x < other.min_x ||
             other.max_y < min_y || max_y < other.min_y);
  }
};

inline double distance(const Point2& a, const Point2& b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

inline double squaredDistancePointAabb(const Point2& p, const AABB2& box) {
  const double dx = std::max({box.min_x - p.x, 0.0, p.x - box.max_x});
  const double dy = std::max({box.min_y - p.y, 0.0, p.y - box.max_y});
  return dx * dx + dy * dy;
}

inline double squaredDistancePointSegment(const Point2& p, const Point2& a,
                                          const Point2& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 <= std::numeric_limits<double>::epsilon()) {
    const double px = p.x - a.x;
    const double py = p.y - a.y;
    return px * px + py * py;
  }
  const double raw_t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
  const double t = std::clamp(raw_t, 0.0, 1.0);
  const Point2 closest{a.x + t * dx, a.y + t * dy};
  const double px = p.x - closest.x;
  const double py = p.y - closest.y;
  return px * px + py * py;
}

inline bool segmentIntersectsAabb(const Point2& a, const Point2& b,
                                  const AABB2& box) {
  double t_min = 0.0;
  double t_max = 1.0;
  const double origin[2] = {a.x, a.y};
  const double delta[2] = {b.x - a.x, b.y - a.y};
  const double min_v[2] = {box.min_x, box.min_y};
  const double max_v[2] = {box.max_x, box.max_y};

  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(delta[axis]) <= std::numeric_limits<double>::epsilon()) {
      if (origin[axis] < min_v[axis] || max_v[axis] < origin[axis]) {
        return false;
      }
      continue;
    }
    const double inv_d = 1.0 / delta[axis];
    double t1 = (min_v[axis] - origin[axis]) * inv_d;
    double t2 = (max_v[axis] - origin[axis]) * inv_d;
    if (t2 < t1) {
      std::swap(t1, t2);
    }
    t_min = std::max(t_min, t1);
    t_max = std::min(t_max, t2);
    if (t_max < t_min) {
      return false;
    }
  }
  return true;
}

inline bool allAabbCornersInsideCircle(const AABB2& box, const Point2& center,
                                       double radius) {
  const double r2 = radius * radius;
  const Point2 corners[4] = {{box.min_x, box.min_y},
                             {box.max_x, box.min_y},
                             {box.min_x, box.max_y},
                             {box.max_x, box.max_y}};
  for (const Point2& corner : corners) {
    const double dx = corner.x - center.x;
    const double dy = corner.y - center.y;
    if (dx * dx + dy * dy > r2) {
      return false;
    }
  }
  return true;
}

inline int64_t floorToInt(double value) {
  return static_cast<int64_t>(std::floor(value));
}

}  // namespace planner2d
