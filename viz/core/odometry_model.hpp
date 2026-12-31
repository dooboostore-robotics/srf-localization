#pragma once
// 주행 기록 모델 (화면 셋 공용): 보는 로봇의 odom (바퀴) · odometry/filtered (EKF) 와 둘의 차이.
#include <optional>
#include <string>

#include "core/odometry_reading.hpp"
#include "srf_viz/core/topic_slot.hpp"

namespace srf_viz::core {
class TopicService;
}

namespace srf_localization::viz {

struct OdometryGap {
  double distance = 0.0;  // m
  double yaw = 0.0;       // rad, −π..π (EKF − 바퀴)
};

class OdometryModel {
 public:
  explicit OdometryModel(srf_viz::core::TopicService& topics);

  [[nodiscard]] std::optional<OdometryReading> wheel() const;
  [[nodiscard]] std::optional<OdometryReading> filtered() const;
  // 같은 좌표계일 때만 뜻이 있다 (다르면 nullopt)
  [[nodiscard]] std::optional<OdometryGap> gap() const;

  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::Odometry>& wheel_slot() { return wheel_; }
  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::Odometry>& filtered_slot() { return filtered_; }

 private:
  srf_viz::core::TopicSlot<srf_engine::msgs::Odometry>& wheel_;
  srf_viz::core::TopicSlot<srf_engine::msgs::Odometry>& filtered_;
};

}  // namespace srf_localization::viz
