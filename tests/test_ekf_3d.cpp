// 3D (드론처럼 높이가 있는 로봇) EKF: two_d_mode=false 일 때 z · vy · vz 를 추정하고, 기본값 (2D) 은 예전과 비트 단위로 같다.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

std::vector<bool> config(std::initializer_list<int> indices) {
  std::vector<bool> flags(15, false);
  for (const int index : indices) flags[static_cast<std::size_t>(index)] = true;
  return flags;
}

struct Result {
  srf_engine::msgs::Odometry odometry;  // 마지막 odometry/filtered
  double tf_z = -1.0;                   // 마지막 odom → base TF 의 z
};

// 0.1 s 마다 odom 을 내고 (앞으로 1 m/s, 옆 0.2 m/s, 위 0.5 m/s, 0.3 rad/s 회전) 1 s 뒤의 출력을 돌려준다.
Result run(std::map<std::string, srf_engine::ParamValue> parameters) {
  auto time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time_source;
  srf_engine::Context context(options);
  parameters["odom0"] = std::string("odom");
  parameters["frequency"] = 10.0;

  srf_localization::EkfNode ekf(context, "ekf", parameters);
  srf_engine::Node monitor(context, "monitor");
  Result latest;
  monitor.subscribe<srf_engine::msgs::Odometry>(srf_localization::FILTERED_TOPIC_NAME,
                                                [&](const srf_engine::msgs::Odometry& message) { latest.odometry = message; });
  monitor.subscribe<srf_engine::msgs::TFMessage>(
      srf_tf::TF_TOPIC_NAME, [&](const srf_engine::msgs::TFMessage& message) { latest.tf_z = message.transforms.back().transform.translation.z; },
      srf_engine::QOS_TF);
  for (int i = 1; i <= 10; ++i) {
    const double t = 0.1 * i;
    srf_engine::msgs::Odometry odom;
    odom.header = {t, "odom"};
    odom.child_frame_id = "base_link";
    odom.pose.pose.position = {1.0 * t, 0.2 * t, 0.5 * t};
    odom.pose.pose.orientation = srf_engine::math::from_yaw(0.3 * t);
    odom.twist.twist.linear = {1.0, 0.2, 0.5};
    odom.twist.twist.angular.z = 0.3;
    for (const std::size_t k : {0U, 7U, 14U, 35U}) {
      odom.pose.covariance[k] = 0.01;
      odom.twist.covariance[k] = 0.01;
    }
    monitor.publish("odom", odom);
    time_source->set(t + 0.05);
  }
  return latest;
}

}  // namespace

// 기본값 (two_d_mode=true): z · vy · vz 를 켜도 보지 않고, 값은 바꾸기 전 코드가 낸 것과 같다 (1e-12: 다른 CPU · 컴파일러는 마지막 비트가 다르다).
SRF_TEST(ekf_2d_default_is_unchanged) {
  const auto result = run({{"odom0_config", config({0, 1, 2, 5, 6, 7, 8, 11})}});
  const auto& out = result.odometry;
  // 바꾸기 전 (5 상태만 있던) 코드로 같은 입력을 돌려 %a 로 찍은 값
  CHECK_NEAR(0x1.fc07237222f18p-1, out.pose.pose.position.x, 1e-12);
  CHECK_NEAR(0x1.9ef6d26b57692p-3, out.pose.pose.position.y, 1e-12);
  CHECK_EQ(0.0, out.pose.pose.position.z);
  CHECK_NEAR(0x1.316fca06a842dp-2, srf_engine::math::to_rpy(out.pose.pose.orientation).yaw, 1e-12);
  CHECK_NEAR(0x1.f70857b25f46dp-1, out.twist.twist.linear.x, 1e-12);
  CHECK_EQ(0.0, out.twist.twist.linear.y);
  CHECK_EQ(0.0, out.twist.twist.linear.z);
  CHECK_NEAR(0x1.48da35b4b101fp-8, out.pose.covariance[0], 1e-12);
  CHECK_NEAR(0x1.5c48a3d969ecap-8, out.pose.covariance[35], 1e-12);
  CHECK_NEAR(0x1.fe60ebbee9f56p-9, out.twist.covariance[0], 1e-12);
  CHECK_NEAR(0x1.d435021263fd5p-9, out.twist.covariance[35], 1e-12);
  CHECK_EQ(0.0, out.pose.covariance[14]);  // z · vy · vz 칸은 비어 있다
  CHECK_EQ(0.0, out.twist.covariance[7]);
  CHECK_EQ(0.0, result.tf_z);
}

// two_d_mode=false, odom 의 위치 z 를 쓰면: 출력 pose · TF 에 높이가 이어지고 옆 · 위아래 속도도 나온다.
SRF_TEST(ekf_3d_fuses_odom_z_and_publishes_it) {
  const auto result = run({{"two_d_mode", false}, {"odom0_config", config({0, 1, 2, 5, 6, 7, 8, 11})}});
  const auto& out = result.odometry;
  CHECK_NEAR(0.5, out.pose.pose.position.z, 0.05);
  CHECK_NEAR(out.pose.pose.position.z, result.tf_z, 1e-12);
  CHECK_NEAR(0.2, out.twist.twist.linear.y, 0.03);
  CHECK_NEAR(0.5, out.twist.twist.linear.z, 0.03);
  CHECK(out.pose.covariance[14] > 0.0);  // z 분산
  CHECK(out.twist.covariance[7] > 0.0);  // vy 분산
  CHECK(out.twist.covariance[14] > 0.0);  // vz 분산
}

// 드론의 흔한 설정 (속도만: vx vy vz vyaw): 위치 z 측정 없이 vz 를 적분해 높이를 낸다.
SRF_TEST(ekf_3d_integrates_vertical_speed) {
  const auto result = run({{"two_d_mode", false}, {"odom0_config", config({6, 7, 8, 11})}});
  const auto& out = result.odometry;
  // 첫 측정 (0.1 s) 이 원점, 그 뒤 0.9 s 동안 0.5 m/s 이면 0.45 m — vz 가 0 에서 측정 쪽으로 다가가는 동안 덜 오른다 (~0.34)
  CHECK(out.pose.pose.position.z > 0.25);
  CHECK(out.pose.pose.position.z < 0.46);
  CHECK_NEAR(0.5, out.twist.twist.linear.z, 0.03);
  // 옆 속도가 위치에 들어간다 (yaw 0 ~ 0.3 rad 이라 y 는 0.2 m/s 의 옆 이동 + 앞 이동의 회전 몫)
  const auto two_d = run({{"odom0_config", config({6, 7, 8, 11})}});
  CHECK(out.pose.pose.position.y > two_d.odometry.pose.pose.position.y + 0.1);
}
