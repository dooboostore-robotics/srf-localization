#include "srf_localization/wheel_slip_detector.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace srf_localization {

using srf_engine::msgs::Pose2D;

std::optional<WheelSlip> WheelSlipDetector::add(const Pose2D& wheels, const ScanMatch& match) {
  if (!usable(match)) {
    reset();
    return std::nullopt;
  }
  window_.push_back({std::remainder(wheels.theta, 2.0 * std::numbers::pi),
                     std::remainder(match.delta.theta, 2.0 * std::numbers::pi), wheels.x, match.delta.x});
  if (window_.size() > 64) window_.pop_front();
  if (const auto slip = check(WheelSlip::Kind::Rotation)) return slip;
  return check(WheelSlip::Kind::Translation);
}

std::optional<WheelSlip> WheelSlipDetector::check(WheelSlip::Kind kind) const {
  const bool rotation = kind == WheelSlip::Kind::Rotation;
  const double window_min = rotation ? options_.rotation_window_min : options_.distance_window_min;
  const double window_max = rotation ? options_.rotation_window_max : options_.distance_window_max;
  const double tolerance = rotation ? options_.rotation_tolerance : options_.distance_tolerance;
  const double ratio = rotation ? options_.rotation_tolerance_ratio : options_.distance_tolerance_ratio;
  WheelSlip sum{kind, 0.0, 0.0};
  // Newest first, so a slip that just started is judged alone and not averaged with the good motion before it.
  for (auto motion = window_.rbegin(); motion != window_.rend(); ++motion) {
    const double wheels = rotation ? motion->wheel_turn : motion->wheel_distance;
    if (wheels * sum.wheels < 0.0) break;  // the robot turned back: opposite motions would cancel out
    sum.wheels += wheels;
    sum.lidar += rotation ? motion->lidar_turn : motion->lidar_distance;
    if (std::abs(sum.wheels) > window_max && motion != window_.rbegin()) break;
    if (std::abs(sum.wheels) < window_min) continue;
    // Only wheels running ahead of the body count; a body that moved more than the wheels was pushed, not slipping.
    const double behind = (sum.wheels - sum.lidar) * (sum.wheels > 0.0 ? 1.0 : -1.0);
    if (behind > std::max(tolerance, ratio * std::abs(sum.wheels))) return sum;
  }
  return std::nullopt;
}

}  // namespace srf_localization
