#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#include "srf_engine/msgs.hpp"

namespace wheel_slip_test {

// Scan of a 4 m x 3 m room with a box in it, taken from `pose` (no range noise, 1 deg resolution).
inline srf_engine::msgs::LaserScan scan_room(const srf_engine::msgs::Pose2D& pose, double stamp = 0.0) {
  using Wall = std::array<double, 4>;  // x1 y1 x2 y2
  constexpr std::array<Wall, 8> kWalls = {{{-2.0, -1.5, 2.0, -1.5},
                                           {2.0, -1.5, 2.0, 1.5},
                                           {2.0, 1.5, -2.0, 1.5},
                                           {-2.0, 1.5, -2.0, -1.5},
                                           {0.8, 0.6, 1.3, 0.6},
                                           {1.3, 0.6, 1.3, 1.0},
                                           {1.3, 1.0, 0.8, 1.0},
                                           {0.8, 1.0, 0.8, 0.6}}};
  srf_engine::msgs::LaserScan scan;
  scan.header.stamp = stamp;
  scan.header.frame_id = "laser";
  scan.angle_increment = std::numbers::pi / 180.0;
  scan.angle_max = 2.0 * std::numbers::pi;
  scan.range_min = 0.1;
  scan.range_max = 12.0;
  for (int i = 0; i < 360; ++i) {
    const double angle = pose.theta + i * scan.angle_increment;
    const double dx = std::cos(angle), dy = std::sin(angle);
    double range = std::numeric_limits<double>::infinity();
    for (const auto& [x1, y1, x2, y2] : kWalls) {
      const double ex = x2 - x1, ey = y2 - y1, cross = dx * ey - dy * ex;
      if (std::abs(cross) < 1e-12) continue;
      const double t = ((x1 - pose.x) * ey - (y1 - pose.y) * ex) / cross;
      const double u = ((x1 - pose.x) * dy - (y1 - pose.y) * dx) / cross;
      if (t > 0.0 && u >= 0.0 && u <= 1.0) range = std::min(range, t);
    }
    scan.ranges.push_back(static_cast<float>(range));
  }
  return scan;
}

}  // namespace wheel_slip_test
