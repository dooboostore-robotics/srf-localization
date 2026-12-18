#pragma once

#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_localization {

struct ScanMatcherOptions {
  int max_iterations = 50;
  double pair_distance = 0.10;         // m, points farther apart than this are not pairs
  double coarse_pair_distance = 0.30;  // m, same limit for the first few iterations
  double trim = 0.8;                   // keep this share of the closest pairs (people, moved objects)
};

struct ScanMatch {
  srf_engine::msgs::Pose2D delta;  // current frame expressed in the reference frame
  double rms = 0.0;                // m, over the kept pairs; infinity when the match failed
  double overlap = 0.0;            // share of current points that found a pair
};

// Finite ranges of `scan` as points in the base frame. `sensor` is the lidar pose in the base frame (its yaw included).
// Returns closer than `min_range` or beyond `max_range` are dropped (0 = only the scan's own `range_min` / `range_max`),
// and at most `max_points` evenly spaced points are kept.
[[nodiscard]] std::vector<srf_engine::msgs::Point> scan_to_points(const srf_engine::msgs::LaserScan& scan,
                                                                  const srf_engine::msgs::Transform& sensor,
                                                                  double min_range, double max_range,
                                                                  std::size_t max_points);

// Point-to-line ICP in the plane: the motion that puts `current` on top of `reference`, starting from `guess`.
// Point-to-line is used because point-to-point stays biased toward the guess during rotation.
[[nodiscard]] ScanMatch match_scans(const std::vector<srf_engine::msgs::Point>& reference,
                                    const std::vector<srf_engine::msgs::Point>& current,
                                    const srf_engine::msgs::Pose2D& guess, const ScanMatcherOptions& options = {});

}  // namespace srf_localization
