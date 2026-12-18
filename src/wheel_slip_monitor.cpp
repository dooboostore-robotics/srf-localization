#include "srf_localization/wheel_slip_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace srf_localization {

using namespace srf_engine;

namespace {

constexpr double kOdometryHistory = 5.0;  // s
constexpr double kOdometryGap = 0.5;      // s, do not interpolate over a longer silence
constexpr int kMaxFailures = 3;           // then the surroundings changed too much: start from a new keyframe

double wrap(double angle) { return std::remainder(angle, 2.0 * std::numbers::pi); }

// Pose of `to` as seen from `from`.
msgs::Pose2D relative(const msgs::Pose2D& from, const msgs::Pose2D& to) {
  const double c = std::cos(from.theta), s = std::sin(from.theta);
  const double dx = to.x - from.x, dy = to.y - from.y;
  return {c * dx + s * dy, -s * dx + c * dy, wrap(to.theta - from.theta)};
}

}  // namespace

void WheelSlipMonitor::add_odometry(double stamp, const msgs::Pose2D& pose) {
  if (!odometry_.empty() && stamp <= odometry_.back().stamp) {
    if (stamp > odometry_.back().stamp - kOdometryHistory) return;  // repeated or out of order
    odometry_.clear();                                              // the clock went back (a replay restarted)
    keyframe_pose_.reset();
    detector_.reset();
  }
  odometry_.push_back({stamp, pose});
  while (odometry_.front().stamp < stamp - kOdometryHistory) odometry_.pop_front();
}

std::optional<msgs::Pose2D> WheelSlipMonitor::odometry_at(double stamp) const {
  const auto after = std::lower_bound(odometry_.begin(), odometry_.end(), stamp,
                                      [](const Sample& sample, double value) { return sample.stamp < value; });
  if (after == odometry_.end()) return std::nullopt;
  if (after->stamp == stamp) return after->pose;
  if (after == odometry_.begin()) return std::nullopt;
  const auto before = std::prev(after);
  if (after->stamp - before->stamp > kOdometryGap) return std::nullopt;
  const double t = (stamp - before->stamp) / (after->stamp - before->stamp);
  return msgs::Pose2D{std::lerp(before->pose.x, after->pose.x, t), std::lerp(before->pose.y, after->pose.y, t),
                      before->pose.theta + t * wrap(after->pose.theta - before->pose.theta)};
}

std::optional<WheelSlipResult> WheelSlipMonitor::add_scan(const msgs::LaserScan& scan, const msgs::Transform& sensor) {
  const auto pose = odometry_at(scan.header.stamp);
  if (!pose) {  // motion is missing: the pairs before and after it do not belong together
    keyframe_pose_.reset();
    detector_.reset();
    return std::nullopt;
  }
  if (keyframe_pose_) {
    const auto wheels = relative(*keyframe_pose_, *pose);
    if (std::abs(wheels.theta) < options_.keyframe_angle &&
        std::hypot(wheels.x, wheels.y) < options_.keyframe_distance)
      return std::nullopt;
    auto points = scan_to_points(scan, sensor, options_.min_range, options_.max_range, options_.max_points);
    const auto match = match_scans(keyframe_points_, points, wheels);
    if (!detector_.usable(match) && ++failures_ < kMaxFailures) return WheelSlipResult{};  // try the next scan
    WheelSlipResult result{detector_.usable(match), detector_.add(wheels, match)};
    keyframe_pose_ = pose;
    keyframe_points_ = std::move(points);
    failures_ = 0;
    return result;
  }
  keyframe_pose_ = pose;
  keyframe_points_ = scan_to_points(scan, sensor, options_.min_range, options_.max_range, options_.max_points);
  failures_ = 0;
  return std::nullopt;
}

}  // namespace srf_localization
