#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_localization/scan_matcher.hpp"
#include "srf_localization/wheel_slip_detector.hpp"
#include "srf_localization/wheel_slip_monitor.hpp"

#include "test_framework.hpp"
#include "wheel_slip_room.hpp"

namespace {

using namespace srf_localization;
using srf_engine::msgs::Pose2D;
using wheel_slip_test::scan_room;

constexpr double kDegree = std::numbers::pi / 180.0;

std::vector<srf_engine::msgs::Point> points_from(const Pose2D& pose) {
  return scan_to_points(scan_room(pose), {}, 0.1, 10.0, 250);
}

ScanMatch lidar_saw(double x, double degrees) { return {{x, 0.0, degrees * kDegree}, 0.005, 0.95}; }

Pose2D wheels_moved(double x, double degrees) { return {x, 0.0, degrees * kDegree}; }

// Drives for `seconds` at `v`, `w` (what the wheels report) while the body follows with `grip` of that motion.
// Returns whether a slip was reported and how many scans were compared.
struct Drive {
  bool slip = false;
  int compared = 0;
};
Drive drive(WheelSlipMonitor& monitor, double seconds, double v, double w, double grip) {
  Drive result;
  Pose2D wheels, body{-0.5, -0.3, 0.2};
  for (int tick = 0; tick <= static_cast<int>(seconds * 50.0); ++tick) {
    const double stamp = 1.0 + tick * 0.02;
    monitor.add_odometry(stamp, wheels);
    if (tick % 5 == 0) {
      if (const auto checked = monitor.add_scan(scan_room(body, stamp), {})) {
        result.compared += checked->usable ? 1 : 0;
        result.slip = result.slip || checked->slip.has_value();
      }
    }
    for (auto [pose, factor] : {std::pair{&wheels, 1.0}, std::pair{&body, grip}}) {
      pose->x += factor * v * 0.02 * std::cos(pose->theta);
      pose->y += factor * v * 0.02 * std::sin(pose->theta);
      pose->theta += factor * w * 0.02;
    }
  }
  return result;
}

}  // namespace

SRF_TEST(scan_matcher_finds_the_motion_between_two_scans) {
  const Pose2D from{-0.5, -0.2, 0.3};
  const Pose2D motion{0.08, 0.02, 12.0 * kDegree};
  const Pose2D to{from.x + motion.x * std::cos(from.theta) - motion.y * std::sin(from.theta),
                  from.y + motion.x * std::sin(from.theta) + motion.y * std::cos(from.theta),
                  from.theta + motion.theta};
  const auto match = match_scans(points_from(from), points_from(to), {});  // no hint at all
  CHECK_NEAR(motion.x, match.delta.x, 0.005);
  CHECK_NEAR(motion.y, match.delta.y, 0.005);
  CHECK_NEAR(motion.theta, match.delta.theta, 0.3 * kDegree);
  CHECK(match.rms < 0.02);
  CHECK(match.overlap > 0.9);
}

SRF_TEST(scan_matcher_rejects_scans_without_enough_points) {
  const std::vector<srf_engine::msgs::Point> few(5);
  CHECK(std::isinf(match_scans(few, points_from({}), {}).rms));
  CHECK(std::isinf(match_scans(points_from({}), few, {}).rms));
}

SRF_TEST(scan_to_points_applies_the_sensor_pose_and_limits) {
  srf_engine::msgs::LaserScan scan;
  scan.angle_increment = std::numbers::pi / 2.0;
  scan.ranges = {1.0F, 0.1F, 2.0F, INFINITY};  // front, left (too close), back, right (nothing)
  srf_engine::msgs::Transform sensor;
  sensor.translation.x = -0.1;
  const auto points = scan_to_points(scan, sensor, 0.25, 3.5, 250);
  CHECK_EQ(std::size_t{2}, points.size());
  CHECK_NEAR(0.9, points[0].x, 1e-6);
  CHECK_NEAR(-2.1, points[1].x, 1e-6);
  scan.range_min = 0.05;
  scan.range_max = 1.5;  // 0 = the scan's own limits: the 0.1 return comes back, the 2.0 one goes
  const auto own = scan_to_points(scan, sensor, 0.0, 0.0, 250);
  CHECK_EQ(std::size_t{2}, own.size());
  CHECK_NEAR(-0.1, own[1].x, 1e-6);
  CHECK_NEAR(0.1, own[1].y, 1e-6);
  CHECK_EQ(std::size_t{100}, scan_to_points(scan_room({}), {}, 0.1, 10.0, 100).size());
}

SRF_TEST(wheel_slip_needs_a_full_window) {
  WheelSlipDetector detector;
  CHECK(!detector.add(wheels_moved(0.0, 10.0), lidar_saw(0.0, 4.5)));
  CHECK(!detector.add(wheels_moved(0.0, 10.0), lidar_saw(0.0, 4.5)));
  const auto slip = detector.add(wheels_moved(0.0, 11.0), lidar_saw(0.0, 5.0));
  CHECK(slip.has_value());
  CHECK(slip->kind == WheelSlip::Kind::Rotation);
  CHECK_NEAR(31.0 * kDegree, slip->wheels, 1e-9);
  CHECK_NEAR(14.0 * kDegree, slip->lidar, 1e-9);
}

SRF_TEST(wheel_slip_is_not_hidden_by_a_long_good_rotation) {
  WheelSlipDetector detector;
  for (int i = 0; i < 70; ++i) CHECK(!detector.add(wheels_moved(0.0, -10.5), lidar_saw(0.0, -10.0)));
  bool found = false;
  for (int i = 0; i < 4; ++i) found = found || detector.add(wheels_moved(0.0, -10.5), lidar_saw(0.0, -4.0));
  CHECK(found);
}

SRF_TEST(wheel_slip_clears_when_the_body_follows_again) {
  WheelSlipDetector detector;
  for (int i = 0; i < 4; ++i) (void)detector.add(wheels_moved(0.0, 10.0), lidar_saw(0.0, 3.0));
  std::optional<WheelSlip> last;
  for (int i = 0; i < 7; ++i) last = detector.add(wheels_moved(0.0, 10.0), lidar_saw(0.0, 9.8));
  CHECK(!last);
}

SRF_TEST(wheel_slip_ignores_bad_matches_and_a_pushed_body) {
  WheelSlipDetector detector;
  ScanMatch bad = lidar_saw(0.0, 0.0);
  bad.rms = 0.05;
  for (int i = 0; i < 10; ++i) CHECK(!detector.add(wheels_moved(0.0, 10.0), bad));
  for (int i = 0; i < 10; ++i) CHECK(!detector.add(wheels_moved(0.0, 10.0), lidar_saw(0.0, 20.0)));
}

SRF_TEST(wheel_slip_detects_a_held_robot_on_a_straight_line) {
  WheelSlipDetector detector;
  CHECK(!detector.add(wheels_moved(0.11, 0.0), lidar_saw(0.01, 0.0)));
  const auto slip = detector.add(wheels_moved(0.11, 0.0), lidar_saw(0.01, 0.0));
  CHECK(slip.has_value());
  CHECK(slip->kind == WheelSlip::Kind::Translation);
  CHECK_NEAR(0.22, slip->wheels, 1e-9);
}

SRF_TEST(wheel_slip_monitor_stays_quiet_while_the_body_follows) {
  for (const auto& [v, w] : {std::pair{0.0, 0.4}, std::pair{0.0, -0.4}, std::pair{0.1, 0.0}, std::pair{0.08, 0.2}}) {
    WheelSlipMonitor monitor;
    const auto result = drive(monitor, 8.0, v, w, 0.95);
    CHECK(result.compared >= 4);
    CHECK(!result.slip);
  }
}

SRF_TEST(wheel_slip_monitor_reports_a_body_left_behind) {
  for (const auto& [v, w] : {std::pair{0.0, 0.4}, std::pair{0.0, -0.4}, std::pair{0.1, 0.0}}) {
    for (const double grip : {0.0, 0.4}) {
      WheelSlipMonitor monitor;
      CHECK(drive(monitor, 8.0, v, w, grip).slip);
    }
  }
}

SRF_TEST(wheel_slip_monitor_does_not_bridge_missing_odometry) {
  WheelSlipMonitor monitor;
  monitor.add_odometry(0.0, {});
  CHECK(!monitor.add_scan(scan_room({}, 0.0), {}));
  monitor.add_odometry(3.0, {0.0, 0.0, 1.0});  // 3 s of silence, then a turned robot
  CHECK(!monitor.add_scan(scan_room({}, 1.5), {}));
  CHECK(!monitor.add_scan(scan_room({}, 3.0), {}));  // only a new keyframe
}
