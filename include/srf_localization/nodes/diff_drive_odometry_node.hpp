#pragma once

#include <array>
#include <map>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/topic.hpp"

namespace srf_localization {

inline constexpr const char* ODOM_TOPIC_NAME = "odom";

// 차동 구동 오도메트리: joint_states의 바퀴 회전각을 적분해 odom 좌표계의 로봇 위치를 추정한다.
// odom 토픽과 (publish_tf=True면) odom -> base_frame TF를 낸다.
class DiffDriveOdometryNode final : public srf_engine::Node {
 public:
  explicit DiffDriveOdometryNode(srf_engine::Context& context, std::string name = "diff_drive_odometry",
                             std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~DiffDriveOdometryNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  [[nodiscard]] double x() const { return x_; }
  [[nodiscard]] double y() const { return y_; }
  [[nodiscard]] double yaw() const { return yaw_; }
  [[nodiscard]] std::uint64_t jumps() const { return jumps_; }

 private:
  void on_joint_states(const srf_engine::msgs::JointState& message);
  void publish_odometry(double stamp, double linear, double angular);

  srf_engine::Parameter<double> wheel_radius_;
  srf_engine::Parameter<double> wheel_separation_;
  srf_engine::Parameter<std::string> left_joint_;
  srf_engine::Parameter<std::string> right_joint_;
  srf_engine::Parameter<std::string> odom_frame_;
  srf_engine::Parameter<std::string> base_frame_;
  srf_engine::Parameter<bool> publish_tf_;
  srf_engine::Parameter<double> jump_threshold_;
  srf_engine::Parameter<std::vector<double>> pose_covariance_diagonal_;
  srf_engine::Parameter<std::vector<double>> twist_covariance_diagonal_;

  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  std::uint64_t jumps_ = 0;
  bool has_previous_ = false;
  double previous_stamp_ = 0.0;
  double previous_left_ = 0.0;
  double previous_right_ = 0.0;
  bool has_last_change_ = false;
  double last_change_ = 0.0;
  double last_linear_ = 0.0;
  double last_angular_ = 0.0;
  srf_tf::TransformBroadcaster broadcaster_;
  srf_engine::Subscription<srf_engine::msgs::JointState> subscription_;
};

}  // namespace srf_localization
