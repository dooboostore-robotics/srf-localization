#include "srf_localization/nodes/wheel_slip_node.hpp"

#include <cstdint>
#include <cstdio>
#include <numbers>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace srf_localization {

using namespace srf_engine;

namespace {

constexpr double kStatusPeriod = 5.0;  // s, keeps the entry in diagnostics_agg from going stale

}  // namespace

WheelSlipNode::WheelSlipNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  const auto positive = [](const double& value) { return value > 0.0; };
  const auto share = [](const double& value) { return value >= 0.0 && value <= 1.0; };
  WheelSlipMonitorOptions options;
  auto& slip = options.slip;
  const auto not_negative = [](const double& value) { return value >= 0.0; };
  options.min_range = declare_parameter<double>("min_range", options.min_range, not_negative).value();
  options.max_range = declare_parameter<double>("max_range", options.max_range, not_negative).value();
  options.max_points = static_cast<std::size_t>(declare_parameter("max_points", static_cast<int>(options.max_points),
                                                                  [](const std::int64_t& value) { return value >= 20; })
                                                    .value());
  slip.rotation_window_min = declare_parameter<double>("rotation_window", slip.rotation_window_min, positive).value();
  slip.rotation_window_max = 2.0 * slip.rotation_window_min;
  slip.rotation_tolerance = declare_parameter<double>("rotation_tolerance", slip.rotation_tolerance, positive).value();
  slip.rotation_tolerance_ratio =
      declare_parameter<double>("rotation_tolerance_ratio", slip.rotation_tolerance_ratio, share).value();
  slip.distance_window_min = declare_parameter<double>("distance_window", slip.distance_window_min, positive).value();
  slip.distance_window_max = 2.0 * slip.distance_window_min;
  slip.distance_tolerance = declare_parameter<double>("distance_tolerance", slip.distance_tolerance, positive).value();
  slip.distance_tolerance_ratio =
      declare_parameter<double>("distance_tolerance_ratio", slip.distance_tolerance_ratio, share).value();
  monitor_ = std::make_unique<WheelSlipMonitor>(options);

  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  subscribe<msgs::Odometry>("odom", [this](const msgs::Odometry& odometry) { on_odometry(odometry); });
  subscribe<msgs::LaserScan>("scan", [this](const msgs::LaserScan& scan) { waiting_ = scan; }, QOS_SENSOR_DATA);
  create_timer(kStatusPeriod, [this] { publish_status(); });
}

WheelSlipNode::~WheelSlipNode() { shutdown(); }

void WheelSlipNode::on_odometry(const msgs::Odometry& odometry) {
  base_frame_ = odometry.child_frame_id;
  const auto& pose = odometry.pose.pose;
  monitor_->add_odometry(odometry.header.stamp,
                         {pose.position.x, pose.position.y, math::yaw_of(pose.orientation)});
  if (!waiting_ || odometry.header.stamp < waiting_->header.stamp) return;
  const auto scan = std::move(*waiting_);
  waiting_.reset();
  check(scan);
}

void WheelSlipNode::check(const msgs::LaserScan& scan) {
  msgs::TransformStamped sensor;
  try {
    sensor = buffer_.lookup_transform(base_frame_, scan.header.frame_id);
  } catch (const srf_tf::TransformException&) {
    return;  // the lidar mount is not on TF yet
  }
  const auto result = monitor_->add_scan(scan, sensor.transform);
  if (result && result->usable) report(result->slip);
}

void WheelSlipNode::report(const std::optional<WheelSlip>& slip) {
  const bool changed = slipping_ != slip.has_value();
  slipping_ = slip.has_value();
  if (slip) {
    const bool rotation = slip->kind == WheelSlip::Kind::Rotation;
    const double scale = rotation ? 180.0 / std::numbers::pi : 1.0;
    char text[96];
    std::snprintf(text, sizeof(text),
                  rotation ? "wheels turned %.0f deg, lidar saw %.0f deg" : "wheels drove %.2f m, lidar saw %.2f m",
                  slip->wheels * scale, slip->lidar * scale);
    message_ = text;
  } else {
    message_ = "wheels and lidar agree";
  }
  if (!changed) return;
  if (slip) logger().warn("Wheel slip: %s", message_.c_str());
  publish("wheel_slip", msgs::Bool{slip.has_value()}, QOS_LATCHED);
  publish_status();
}

void WheelSlipNode::publish_status() {
  if (!slipping_) return;  // nothing compared yet
  msgs::DiagnosticArray array;
  array.header.stamp = now();
  auto& status = array.status.emplace_back();
  status.level = *slipping_ ? 1 : 0;
  status.name = name() + ": wheel slip";
  status.message = message_;
  publish("diagnostics", std::move(array));
}

}  // namespace srf_localization
