#include <memory>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_localization/nodes/wheel_slip_node.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"
#include "wheel_slip_room.hpp"

SRF_TEST(wheel_slip_node_publishes_when_the_robot_stays_behind) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_localization::WheelSlipNode node(context);
  srf_engine::Node monitor(context, "monitor");
  std::vector<bool> published;
  monitor.subscribe<srf_engine::msgs::Bool>(
      "wheel_slip", [&](const srf_engine::msgs::Bool& message) { published.push_back(message.data); });
  srf_tf::StaticTransformBroadcaster mount(monitor);
  srf_engine::msgs::TransformStamped lidar;
  lidar.header.frame_id = "base_footprint";
  lidar.child_frame_id = "laser";
  mount.send_transform(lidar);

  // The wheels turn steadily; the body follows for the first 60 deg and is held after that.
  double wheels = 0.0, body = 0.0;
  for (int tick = 0; tick < 250; ++tick) {
    const double stamp = 1.0 + tick * 0.02;
    if (tick % 5 == 0) monitor.publish("scan", wheel_slip_test::scan_room({0.0, 0.0, body}, stamp));
    srf_engine::msgs::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.child_frame_id = "base_footprint";
    odometry.pose.pose.orientation = srf_engine::math::from_yaw(wheels);
    monitor.publish("odom", odometry);
    wheels += 0.01;
    if (wheels < 1.05) body = wheels;
  }
  CHECK_EQ(std::size_t{2}, published.size());
  if (published.size() == 2) {
    CHECK(!published[0]);
    CHECK(published[1]);
  }
}
