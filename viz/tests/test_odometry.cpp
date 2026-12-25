// 주행 기록 시험: 값 · 차이 · 지도 화살표 겹침 · 터미널 화면 (실제 odom 토픽으로)
#include <chrono>
#include <cmath>
#include <numbers>
#include <thread>

#include "core/odometry_model.hpp"
#include "tui/odometry_plugin.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

namespace {
msgs::Odometry odom(double x, double yaw_deg, double v) {
  msgs::Odometry o;
  o.header.frame_id = "odom";
  o.pose.pose.position.x = x;
  o.pose.pose.orientation = srf_engine::math::from_yaw(yaw_deg * std::numbers::pi / 180.0);
  o.twist.twist.linear.x = v;
  return o;
}
}  // namespace

SRF_TEST(odometry_screen_shows_wheel_ekf_and_gap) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_localization::viz::OdometryTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 30);

  drive.press("o");  // 탭 글자 = 바로 그 탭
  CHECK(drive.shows("Main › Odometry"));
  CHECK(drive.shows("wheels (odom): none"));
  for (int i = 0; i < 50 && !drive.shows("difference"); ++i) {
    robot.publish("odom", odom(1.0, 0.0, 0.1), srf_engine::QOS_SENSOR_DATA);
    robot.publish("odometry/filtered", odom(1.3, 10.0, 0.1), srf_engine::QOS_SENSOR_DATA);
    std::this_thread::sleep_for(10ms);
    drive.draw();
  }
  CHECK(drive.shows("[odom] x 1.00  y 0.00  yaw 0.0°  v 0.10 m/s"));
  CHECK(drive.shows("difference (EKF − wheels): 0.300 m · 10.0°"));
  CHECK(drive.shows("On the map: Wheel arrow: ○ off"));
  drive.press("1").press("enter");
  CHECK(app.map().layer("odom")->visible());
}
