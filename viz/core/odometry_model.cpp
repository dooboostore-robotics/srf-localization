#include "core/odometry_model.hpp"

#include <cmath>
#include <numbers>

#include "srf_engine/qos.hpp"
#include "srf_viz/core/services/topic_service.hpp"

namespace srf_localization::viz {

namespace msgs = srf_engine::msgs;

OdometryModel::OdometryModel(srf_viz::core::TopicService& topics)
    : wheel_(topics.subscribe<msgs::Odometry>("odom", srf_engine::QOS_SENSOR_DATA)),
      filtered_(topics.subscribe<msgs::Odometry>("odometry/filtered", srf_engine::QOS_SENSOR_DATA)) {}

std::optional<OdometryReading> OdometryModel::wheel() const {
  const auto m = wheel_.latest();
  return m ? std::optional<OdometryReading>(OdometryReading(*m)) : std::nullopt;
}

std::optional<OdometryReading> OdometryModel::filtered() const {
  const auto m = filtered_.latest();
  return m ? std::optional<OdometryReading>(OdometryReading(*m)) : std::nullopt;
}

std::optional<OdometryGap> OdometryModel::gap() const {
  const auto a = wheel();
  const auto b = filtered();
  if (!a || !b || a->frame() != b->frame()) return std::nullopt;
  double dyaw = std::remainder(b->pose().yaw - a->pose().yaw, 2.0 * std::numbers::pi);
  return OdometryGap{std::hypot(b->pose().x - a->pose().x, b->pose().y - a->pose().y), dyaw};
}

}  // namespace srf_localization::viz
