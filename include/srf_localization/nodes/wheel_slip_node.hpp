#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>

#include "srf_engine/node.hpp"
#include "srf_localization/wheel_slip_monitor.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_localization {

// Compares wheel odometry with the motion seen by the lidar and reports when the wheels turn but the robot does not
// follow (held back, blocked, a wheel in the air).
//   in:  odom (Odometry), scan (LaserScan), TF base -> lidar
//   out: wheel_slip (Bool, latched, on change), diagnostics "<node>: wheel slip"
// It only reports. Stopping the robot is the application's decision.
class WheelSlipNode final : public srf_engine::Node {
 public:
  explicit WheelSlipNode(srf_engine::Context& context, std::string name = "wheel_slip",
                         std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~WheelSlipNode() override;

 private:
  void on_odometry(const srf_engine::msgs::Odometry& odometry);
  void check(const srf_engine::msgs::LaserScan& scan);
  void report(const std::optional<WheelSlip>& slip);
  void publish_status();

  // One node's callbacks never run at the same time, so the members need no lock.
  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  std::unique_ptr<WheelSlipMonitor> monitor_;
  std::optional<srf_engine::msgs::LaserScan> waiting_;  // newest scan, until odometry has passed its stamp
  std::string base_frame_;                              // child_frame_id of the odometry
  std::optional<bool> slipping_;                        // last published value
  std::string message_;                                 // the same in words
};

}  // namespace srf_localization
