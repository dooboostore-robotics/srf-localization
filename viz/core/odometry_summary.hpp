#pragma once

#include <cmath>
#include <cstdio>
#include <string>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_localization::viz {

// Qt 독과 TUI 탭이 같이 쓰는 글자 요약 (web 의 odom · filtered 화살표 대신 숫자로).
inline std::string odom_text(const srf_engine::msgs::Odometry& odom) {
  const auto& pose = odom.pose.pose;
  const auto& twist = odom.twist.twist;
  char text[160];
  std::snprintf(text, sizeof(text), "[%s] x %.2f  y %.2f  yaw %.1f°  v %.2f m/s  w %.2f rad/s", odom.header.frame_id.c_str(), pose.position.x,
                pose.position.y, srf_engine::math::yaw_of(pose.orientation) * 180.0 / M_PI, twist.linear.x, twist.angular.z);
  return text;
}

// 바퀴 odom 과 EKF 결과가 얼마나 벌어졌나 (같은 frame 일 때만 뜻이 있다 — 다르면 빈 글자)
inline std::string gap_text(const srf_engine::msgs::Odometry& wheel, const srf_engine::msgs::Odometry& filtered) {
  if (wheel.header.frame_id != filtered.header.frame_id) return "";
  const auto& a = wheel.pose.pose;
  const auto& b = filtered.pose.pose;
  double dyaw = std::fmod(srf_engine::math::yaw_of(b.orientation) - srf_engine::math::yaw_of(a.orientation), 2.0 * M_PI);
  if (dyaw > M_PI) dyaw -= 2.0 * M_PI;
  if (dyaw < -M_PI) dyaw += 2.0 * M_PI;
  return srf_engine::i18n::text("srf-localization.common.difference_ekf_wheels_m", std::hypot(b.position.x - a.position.x, b.position.y - a.position.y), dyaw * 180.0 / M_PI);
}

}  // namespace srf_localization::viz
