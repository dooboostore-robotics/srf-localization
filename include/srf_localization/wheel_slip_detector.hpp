#pragma once

#include <deque>
#include <optional>

#include "srf_engine/msgs.hpp"
#include "srf_localization/scan_matcher.hpp"

namespace srf_localization {

struct WheelSlipOptions {
  double rotation_window_min = 0.5236;  // rad (30 deg), judge rotation once the wheels turned the robot this much
  double rotation_window_max = 1.0472;  // rad (60 deg), older motion is left out so it cannot hide a new slip
  double rotation_tolerance = 0.1047;   // rad (6 deg), allowed difference ...
  double rotation_tolerance_ratio = 0.25;  // ... or this share of the wheel rotation, whichever is larger
  double distance_window_min = 0.20;       // m, the same for straight motion
  double distance_window_max = 0.40;       // m
  double distance_tolerance = 0.08;        // m
  double distance_tolerance_ratio = 0.5;
  double max_rms = 0.02;      // m, scan matches worse than this are not judged
  double min_overlap = 0.80;  // the same for the share of matched points
};

struct WheelSlip {
  enum class Kind { Rotation, Translation };
  Kind kind = Kind::Rotation;
  double wheels = 0.0;  // motion the wheels report (rad or m)
  double lidar = 0.0;   // motion the scans show over the same interval
};

// Compares the motion reported by the wheels with the motion seen by the lidar, over a sliding window of keyframe
// pairs. Wheels that turn while the body stays behind (held back, blocked, a wheel in the air) make the
// two disagree. Not thread-safe.
class WheelSlipDetector {
 public:
  explicit WheelSlipDetector(WheelSlipOptions options = {}) : options_(options) {}

  // One keyframe pair: the wheel motion and the scan match between the same two moments. Pairs must follow each other
  // without a gap; call reset() when a pair was lost. Returns the slip when the window shows one.
  std::optional<WheelSlip> add(const srf_engine::msgs::Pose2D& wheels, const ScanMatch& match);

  // A match good enough to be compared with the wheels.
  [[nodiscard]] bool usable(const ScanMatch& match) const {
    return match.rms <= options_.max_rms && match.overlap >= options_.min_overlap;
  }
  void reset() { window_.clear(); }

 private:
  struct Motion {
    double wheel_turn, lidar_turn;          // rad
    double wheel_distance, lidar_distance;  // m, along the robot's heading at the first keyframe
  };
  [[nodiscard]] std::optional<WheelSlip> check(WheelSlip::Kind kind) const;

  WheelSlipOptions options_;
  std::deque<Motion> window_;
};

}  // namespace srf_localization
