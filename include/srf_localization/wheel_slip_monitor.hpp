#pragma once

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_localization/scan_matcher.hpp"
#include "srf_localization/wheel_slip_detector.hpp"

namespace srf_localization {

struct WheelSlipMonitorOptions {
  double keyframe_angle = 0.1745;   // rad (10 deg), match a scan once the wheels turned the robot this much ...
  double keyframe_distance = 0.10;  // m ... or drove it this far
  double min_range = 0.0;           // m, 0 = the scan's range_min. Set it beyond parts of the robot the lidar sees
  double max_range = 0.0;           // m, 0 = the scan's range_max
  std::size_t max_points = 250;     // per scan; matching time grows with the square of this
  WheelSlipOptions slip;
};

struct WheelSlipResult {
  bool usable = false;            // false: the scans did not match well enough to say anything
  std::optional<WheelSlip> slip;  // set while the wheels run ahead of the body
};

// Picks keyframes out of the odometry and scan streams and feeds them to WheelSlipDetector. It knows nothing about
// topics or TF, so recorded data can be replayed through it. Not thread-safe.
class WheelSlipMonitor {
 public:
  explicit WheelSlipMonitor(WheelSlipMonitorOptions options = {}) : options_(options), detector_(options.slip) {}

  void add_odometry(double stamp, const srf_engine::msgs::Pose2D& pose);

  // `sensor` is the lidar pose in the base frame. The odometry up to the scan stamp must have been added before.
  // Returns nothing while the robot has not moved far enough since the last keyframe.
  std::optional<WheelSlipResult> add_scan(const srf_engine::msgs::LaserScan& scan,
                                          const srf_engine::msgs::Transform& sensor);

 private:
  struct Sample {
    double stamp;
    srf_engine::msgs::Pose2D pose;
  };
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> odometry_at(double stamp) const;

  WheelSlipMonitorOptions options_;
  WheelSlipDetector detector_;
  std::deque<Sample> odometry_;
  std::optional<srf_engine::msgs::Pose2D> keyframe_pose_;  // empty until the first scan
  std::vector<srf_engine::msgs::Point> keyframe_points_;
  int failures_ = 0;  // scans in a row that did not match the keyframe
};

}  // namespace srf_localization
