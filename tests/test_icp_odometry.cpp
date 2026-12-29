// icp_odometry: 깊이 카메라 (424x240, 화각 87°x58°) 로 본 합성 방을 손에 들고 움직일 때 odom 이 실제 궤적을 따라가는지 본다.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_tf/tf_topics.hpp"

#include "test_framework.hpp"

namespace {

using srf_localization::IcpOdometry;
using Pose = IcpOdometry::Pose;
using V3 = std::array<double, 3>;

constexpr double kDeg = srf_engine::math::kPi / 180.0;

Pose make_pose(V3 t, const srf_engine::msgs::Quaternion& q) {
  Pose p;
  for (int col = 0; col < 3; ++col) {
    const auto c = srf_engine::math::rotate(q, srf_engine::msgs::Vector3{col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    p.rotation[col] = c.x, p.rotation[3 + col] = c.y, p.rotation[6 + col] = c.z;
  }
  p.translation = t;
  return p;
}
V3 rotate(const Pose& p, const V3& v) {
  const auto& r = p.rotation;
  return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}
Pose compose(const Pose& a, const Pose& b) {
  Pose c;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) c.rotation[i * 3 + j] = a.rotation[i * 3] * b.rotation[j] + a.rotation[i * 3 + 1] * b.rotation[3 + j] + a.rotation[i * 3 + 2] * b.rotation[6 + j];
  const V3 t = rotate(a, b.translation);
  c.translation = {t[0] + a.translation[0], t[1] + a.translation[1], t[2] + a.translation[2]};
  return c;
}
Pose inverse(const Pose& a) {
  Pose c;
  const auto& r = a.rotation;
  c.rotation = {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
  const V3 t = rotate(c, a.translation);
  c.translation = {-t[0], -t[1], -t[2]};
  return c;
}
double yaw_of(const Pose& p) { return std::atan2(p.rotation[3], p.rotation[0]); }
double angle_between(const Pose& a, const Pose& b) {  // 두 회전 사이 각
  const Pose d = compose(inverse(a), b);
  return std::acos(std::clamp((d.rotation[0] + d.rotation[4] + d.rotation[8] - 1.0) / 2.0, -1.0, 1.0));
}
double distance(const Pose& a, const Pose& b) {
  return std::hypot(a.translation[0] - b.translation[0], a.translation[1] - b.translation[1], a.translation[2] - b.translation[2]);
}
bool finite(const Pose& p) {
  for (double v : p.rotation) if (!std::isfinite(v)) return false;
  for (double v : p.translation) if (!std::isfinite(v)) return false;
  return true;
}

// 광학 좌표 (z 앞 · x 오른쪽 · y 아래) → base (x 앞 · y 왼쪽 · z 위), 카메라는 base 앞 10 cm
// 기존 시험은 cpu 로 고정 (GPU 유무에 따라 숫자가 바뀌지 않게). GPU 는 icp_odometry_gpu_matches_cpu 에서 따로
IcpOdometry::Options on_cpu(IcpOdometry::Options options = {}) {
  options.device = "cpu";
  return options;
}

const Pose kBaseFromCamera = make_pose({0.1, 0.0, 0.0}, {-0.5, 0.5, -0.5, 0.5});

struct Box {
  V3 lo, hi;
};
// 안에서 보는 방 (벽 높이 2.5 m, 천장 없음, 바닥 z = 0) + 그 안의 상자들. corridor 면 x 로 끝없이 긴 복도 (벽 y = ±1)
struct Scene {
  V3 lo, hi;
  std::vector<Box> boxes;
};

double cast(const Scene& scene, const V3& o, const V3& d) {
  double best = 1e9;
  for (int a = 0; a < 2; ++a) {  // 벽 (안쪽에서 나가는 면)
    if (d[a] > 1e-9) best = std::min(best, (scene.hi[a] - o[a]) / d[a]);
    if (d[a] < -1e-9) best = std::min(best, (scene.lo[a] - o[a]) / d[a]);
  }
  if (o[2] + best * d[2] > 2.5) best = 1e9;  // 벽 위는 비었다
  if (d[2] < -1e-9) best = std::min(best, -o[2] / d[2]);
  for (const Box& box : scene.boxes) {  // slab
    double enter = 0.0, leave = 1e9;
    for (int a = 0; a < 3; ++a) {
      if (std::abs(d[a]) < 1e-12) {
        if (o[a] < box.lo[a] || o[a] > box.hi[a]) enter = 1e9;
        continue;
      }
      double t0 = (box.lo[a] - o[a]) / d[a], t1 = (box.hi[a] - o[a]) / d[a];
      if (t0 > t1) std::swap(t0, t1);
      enter = std::max(enter, t0), leave = std::min(leave, t1);
    }
    if (enter <= leave && enter > 0.0) best = std::min(best, enter);
  }
  return best;
}

// world_from_base 에서 본 깊이 점 구름 (카메라 광학 좌표). 깊이 잡음 0.5 % (2 m 에서 1 cm), quadratic 이면 RealSense 꼴 0.005·z² (4 m 에서 8 cm)
// colors: 점마다 색 — 벽 · 바닥이 30 cm 바둑판 (밝기 0.35 / 0.65) 이다
std::vector<std::array<float, 3>> depth_cloud(const Scene& scene, const Pose& world_from_base, std::mt19937& random, bool quadratic = false,
                                              std::vector<std::array<std::uint8_t, 3>>* colors = nullptr) {
  const Pose camera = compose(world_from_base, kBaseFromCamera);
  const double fx = 212.0 / std::tan(43.5 * kDeg), fy = 120.0 / std::tan(29.0 * kDeg);
  std::normal_distribution<double> noise(0.0, 0.005);
  std::vector<std::array<float, 3>> points;
  points.reserve(424 * 240);
  for (int v = 0; v < 240; ++v)
    for (int u = 0; u < 424; ++u) {
      const V3 ray{(u + 0.5 - 212.0) / fx, (v + 0.5 - 120.0) / fy, 1.0};
      const double depth = cast(scene, camera.translation, rotate(camera, ray));
      if (depth > 8.0) continue;  // 깊이 카메라가 못 재는 거리
      const double z = depth * (1.0 + (quadratic ? depth : 1.0) * noise(random));
      points.push_back({static_cast<float>(ray[0] * z), static_cast<float>(ray[1] * z), static_cast<float>(z)});
      if (colors != nullptr) {
        const V3 d = rotate(camera, ray);
        int tile = 0;
        for (int a = 0; a < 3; ++a) tile += static_cast<int>(std::floor((camera.translation[a] + depth * d[a] + 0.05) / 0.3));
        colors->push_back(tile % 2 == 0 ? std::array<std::uint8_t, 3>{90, 90, 90} : std::array<std::uint8_t, 3>{165, 165, 165});
      }
    }
  return points;
}

// 6 x 5 m 방 + 상자 넷
const Scene kRoom{{-3.0, -2.5, 0.0}, {3.0, 2.5, 2.5},
                  {{{1.9, 1.4, 0.0}, {2.9, 2.4, 0.8}}, {{-2.9, 1.4, 0.0}, {-2.1, 2.4, 1.4}}, {{0.8, -2.4, 0.0}, {1.8, -1.7, 1.0}},
                   {{-1.4, 0.8, 0.0}, {-0.8, 1.4, 0.7}}}};

// 손에 든 카메라: 0.5 m/s 로 걸으며 1 s 뒤 60°/s 로 1.5 s 왼쪽, 0.5 s 곧게, 다시 오른쪽으로 돈다. 높이 · 기울기는 손떨림처럼 흔들린다
std::vector<Pose> handheld_trajectory(int frames, double period) {
  std::vector<Pose> poses;
  double x = -1.2, y = -0.9, yaw = 0.0, t = 0.0;
  constexpr double kStep = 0.001;
  for (int k = 0; k < frames; ++k) {
    for (; t < k * period - 1e-9; t += kStep) {
      const double rate = t < 1.0 ? 0.0 : t < 2.5 ? 60.0 * kDeg : t < 3.0 ? 0.0 : -60.0 * kDeg;
      x += 0.5 * std::cos(yaw) * kStep, y += 0.5 * std::sin(yaw) * kStep, yaw += rate * kStep;
    }
    const double roll = 2.0 * kDeg * std::sin(2.0 * t), pitch = 3.0 * kDeg * std::sin(3.1 * t);
    poses.push_back(make_pose({x, y, 1.2 + 0.03 * std::sin(4.8 * t)}, srf_engine::math::from_rpy(roll, pitch, yaw)));
  }
  return poses;
}

}  // namespace

SRF_TEST(icp_odometry_finds_one_small_step) {
  std::mt19937 random(1);
  IcpOdometry odometry(on_cpu());
  const Pose start = make_pose({-1.0, -0.5, 1.2}, srf_engine::math::from_yaw(0.3));
  const Pose moved = compose(start, make_pose({0.05, 0.02, -0.01}, srf_engine::math::from_rpy(0.01, -0.02, 3.0 * kDeg)));
  CHECK(odometry.add_frame(depth_cloud(kRoom, start, random), kBaseFromCamera, 0.0));
  CHECK(odometry.add_frame(depth_cloud(kRoom, moved, random), kBaseFromCamera, 0.1));
  const Pose truth = compose(inverse(start), moved);
  CHECK(distance(truth, odometry.pose()) < 0.01);
  CHECK(angle_between(truth, odometry.pose()) < 0.5 * kDeg);
  CHECK(odometry.correspondences() > 500);
}

// period: 구름 간격 (s). 시뮬 RealSense 는 약 5.5 Hz (부하 시 더 느리다). quadratic: RealSense 꼴 깊이 잡음 (σ = 0.005·z²)
static void room_run(std::int64_t threads, double period, bool quadratic) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_localization::IcpOdometryNode node(context, "icp_odometry", {{"threads", threads}, {"device", std::string("cpu")}});
  srf_engine::Node monitor(context, "monitor");
  srf_tf::StaticTransformBroadcaster mount(monitor);
  srf_engine::msgs::TransformStamped camera;
  camera.header = {0.0, "base_link"};
  camera.child_frame_id = "camera_depth_optical_frame";
  camera.transform.translation = {0.1, 0.0, 0.0};
  camera.transform.rotation = {-0.5, 0.5, -0.5, 0.5};
  mount.send_transform(camera);
  srf_engine::msgs::Odometry latest;
  int received = 0;
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) {
    latest = message;
    ++received;
  });

  const int kFrames = static_cast<int>(std::lround(5.0 / period));
  const double kPeriod = period;
  const auto truth = handheld_trajectory(kFrames, kPeriod);
  std::mt19937 random(7);
  double total_ms = 0.0, max_ms = 0.0, path = 0.0;
  std::size_t points = 0;
  for (int k = 0; k < kFrames; ++k) {
    const auto cloud_points = depth_cloud(kRoom, truth[static_cast<std::size_t>(k)], random, quadratic);
    points += cloud_points.size();
    const auto cloud = srf_engine::make_cloud(cloud_points, {}, "camera_depth_optical_frame", k * kPeriod);
    if (k > 0) path += distance(truth[static_cast<std::size_t>(k)], truth[static_cast<std::size_t>(k - 1)]);
    const auto begin = std::chrono::steady_clock::now();
    monitor.publish("camera/depth/color/points", cloud);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    if (k > 0) total_ms += ms, max_ms = std::max(max_ms, ms);
  }
  CHECK_EQ(kFrames, received);
  CHECK(path > 2.0);
  const Pose expected = compose(inverse(truth.front()), truth.back());
  const auto& p = latest.pose.pose;
  const Pose found = make_pose({p.position.x, p.position.y, p.position.z}, p.orientation);
  const double error = distance(expected, found);
  const double yaw_error = std::abs(std::remainder(yaw_of(found) - yaw_of(expected), 2.0 * srf_engine::math::kPi));
  std::cout << "    icp_odometry room (threads " << threads << ", " << 1.0 / period << " Hz" << (quadratic ? ", z² noise" : "") << "): path " << path << " m, end error " << error << " m (" << 100.0 * error / path << " %), yaw error "
            << yaw_error / kDeg << " deg, rotation error " << angle_between(expected, found) / kDeg << " deg, failures " << node.failures()
            << ", " << points / kFrames << " points/frame, " << total_ms / (kFrames - 1) << " ms/frame (max " << max_ms << ")\n";
  CHECK(error < 0.03 * path);
  CHECK(yaw_error < 2.0 * kDeg);
  CHECK_EQ(0u, node.failures());
  CHECK_EQ(std::string("odom"), latest.header.frame_id);
  CHECK_EQ(std::string("base_link"), latest.child_frame_id);
}

SRF_TEST(icp_odometry_node_follows_a_handheld_camera_in_a_room) { room_run(0, 0.1, false); }
SRF_TEST(icp_odometry_node_follows_a_handheld_camera_at_realsense_rate) { room_run(0, 1.0 / 5.5, true); }

SRF_TEST(icp_odometry_survives_a_featureless_corridor) {
  const Scene corridor{{-1000.0, -1.0, 0.0}, {1000.0, 1.0, 2.5}, {}};
  std::mt19937 random(3);
  IcpOdometry odometry(on_cpu());
  bool all_finite = true;
  Pose last;
  for (int k = 0; k < 50; ++k) {
    const double t = 0.1 * k;
    const Pose truth = make_pose({0.5 * t, 0.0, 1.2}, srf_engine::math::from_rpy(0.0, 0.0, 5.0 * kDeg * std::sin(t)));
    odometry.add_frame(depth_cloud(corridor, truth, random), kBaseFromCamera, t);
    all_finite = all_finite && finite(odometry.pose());
    last = truth;
  }
  const Pose& found = odometry.pose();
  std::cout << "    icp_odometry corridor: along " << found.translation[0] << " m (truth " << last.translation[0] << "), across "
            << found.translation[1] << " m, height " << found.translation[2] << " m, yaw " << yaw_of(found) / kDeg << " deg (truth "
            << yaw_of(last) / kDeg << ")\n";
  CHECK(all_finite);
  CHECK(std::abs(found.translation[1]) < 0.2);  // 복도를 가로지르는 쪽 · 높이 · 방향은 벽과 바닥이 잡는다
  CHECK(std::abs(found.translation[2]) < 0.2);
  CHECK(std::abs(std::remainder(yaw_of(found) - yaw_of(last), 2.0 * srf_engine::math::kPi)) < 3.0 * kDeg);
  CHECK(std::abs(found.translation[0]) < 10.0);  // 앞뒤는 안 보이니 흘러도 되지만 튀면 안 된다
  // 앞뒤 (x) 가 안 보인다고 알리고 그 방향 공분산만 키운다
  const auto& covariance = odometry.covariance();
  std::cout << "    icp_odometry corridor covariance: x " << covariance[0] << ", y " << covariance[7] << ", z " << covariance[14] << ", yaw " << covariance[35]
            << ", degenerate " << odometry.degenerate() << "\n";
  CHECK(odometry.degenerate());
  CHECK(covariance[0] > 100.0 * covariance[7]);
  CHECK(covariance[0] > 100.0 * covariance[14]);
}

// 긴 맨벽 둘 사이에 서서 제자리에서 한 바퀴 돈다 (RealSense 꼴 잡음 σ = 0.005·z²). 벽을 보는 동안 벽을 따라가는 방향은 아무 모양이 없는데,
// 잡음 섞인 법선 때문에 헤시안에는 보이는 것처럼 나온다 (가장 큰 고유값의 1e-2 배): 그 방향의 흔들리는 고침을 속도로 삼아 자리가 튄다
// (녹화: 손 몸 1 대가 제자리에서 도는 1 s 에 6 m). 반환: 진짜 자리에서 가장 멀어진 거리
static double bare_wall_spin(unsigned seed) {
  const Scene hall{{-30.0, -1.2, 0.0}, {30.0, 2.6, 2.5}, {{{4.0, 1.8, 0.0}, {4.6, 2.6, 1.2}}, {{-4.5, -1.2, 0.0}, {-3.9, -0.6, 0.9}}}};
  std::mt19937 random(seed);
  IcpOdometry::Options options = on_cpu();
  options.ground_segmentation = true, options.hold_tilt = true, options.solution_remapping = true;
  IcpOdometry odometry(options);
  double worst = 0.0;
  for (int k = 0; k < 130; ++k) {
    const double t = 0.1 * k;
    const Pose truth = make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_rpy(0.0, 0.0, 0.6 * std::clamp(t - 1.0, 0.0, 10.5)));
    odometry.add_frame(depth_cloud(hall, truth, random, true), kBaseFromCamera, t);
    worst = std::max(worst, std::hypot(odometry.pose().translation[0], odometry.pose().translation[1]));
  }
  return worst;
}

SRF_TEST(icp_odometry_stays_put_while_spinning_past_bare_walls) {
  double worst = 0.0;
  for (unsigned seed : {1U, 2U, 3U}) {
    const double error = bare_wall_spin(seed);
    std::cout << "    icp_odometry bare wall spin (seed " << seed << "): worst " << error << " m\n";
    worst = std::max(worst, error);
  }
  CHECK(worst < 0.5);
}

// 모양 없는 복도 안에서 걷기 시작해 멈춘다: 앞뒤는 벽 · 바닥 무늬 (색) 로만 잴 수 있다
static double corridor_walk(double color_noise) {
  const Scene corridor{{-1000.0, -1.0, 0.0}, {1000.0, 1.0, 2.5}, {}};
  std::mt19937 random(4);
  IcpOdometry::Options options = on_cpu();
  options.ground_segmentation = true, options.hold_tilt = true, options.solution_remapping = true, options.color_noise = color_noise;
  IcpOdometry odometry(options);
  double x = 0.0, speed = 0.0;
  std::vector<std::array<std::uint8_t, 3>> colors;
  for (int k = 0; k < 80; ++k) {
    const double t = 0.1 * k;
    speed = std::clamp(t < 5.0 ? t - 1.0 : 5.5 - t, 0.0, 0.5);  // 1 m/s² 로 0.5 m/s 까지, 5 – 5.5 s 에 멈춘다
    x += 0.1 * speed;
    colors.clear();
    const auto points = depth_cloud(corridor, make_pose({x, 0.0, 1.2}, srf_engine::math::from_rpy(0.0, 0.0, 3.0 * kDeg * std::sin(t))), random, true, &colors);
    odometry.add_frame(points, kBaseFromCamera, t, nullptr, nullptr, &colors);
  }
  const double along = odometry.pose().translation[0];
  std::cout << "    icp_odometry corridor walk (color_noise " << color_noise << "): along " << along << " m (truth " << x << ")\n";
  return std::abs(along - x);
}

SRF_TEST(icp_odometry_color_measures_a_featureless_corridor) {
  CHECK(corridor_walk(0.0) > 0.5);  // 모양만으로는 알 수 없다
  CHECK(corridor_walk(0.03) < 0.1);
}

// 블라인드 벽: 끝없는 맨벽 1.2 m 앞에서 옆으로 걸으며 손목을 기울인다 (벽 법선 둘레). 보이는 것은 1 m 마다 있는 폭 2 cm 세로줄뿐이고,
// 걷는 동안 자동 노출이 밝기를 1.3 배로 올린다. 모양은 옆 자리도 그 회전도 모른다. 반환: 가장 큰 옆 오차 (m) · 기울기 오차 (rad)
// narrow: 색 화각이 깊이보다 좁다 — 그 밖의 점은 rgb 0 (realsense allow_no_texture_points)
// posts: 벽 앞 0.6 m 에 결 없는 기둥 둘이 서서 걷는 동안 세로줄을 가렸다 드러낸다
static std::array<double, 2> blind_wall_walk(bool photometric, bool narrow = false, bool posts = false, bool depth_check = false) {
  Scene wall{{-1000.0, -1000.0, -1000.0}, {1000.0, 1.2, 1000.0}, {}};
  if (posts) wall.boxes = {{{0.02, 0.6, -0.5}, {0.14, 0.65, 0.5}}, {{0.63, 0.6, -0.5}, {0.80, 0.65, 0.5}}};
  std::mt19937 random(5);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.color_noise = 0.03, options.photometric = photometric, options.photometric_depth_check = depth_check;
  IcpOdometry odometry(options);
  std::array<double, 2> worst{};
  Pose first;
  double x = 0.0;
  for (int k = 0; k < 90; ++k) {
    const double t = k / 30.0;
    x += std::clamp(t < 2.0 ? t - 0.5 : 2.5 - t, 0.0, 0.5) / 30.0;  // 1 m/s² 로 0.5 m/s 까지, 2.5 s 에 멈춘다
    const Pose body = compose(make_pose({x, 0.0, 0.0}, srf_engine::math::from_yaw(90.0 * kDeg)), make_pose({}, srf_engine::math::from_rpy(8.0 * kDeg * std::sin(1.5 * t), 0.0, 0.0)));
    const auto points = depth_cloud(wall, body, random, true);
    std::vector<std::array<std::uint8_t, 3>> colors;
    const Pose camera = compose(body, kBaseFromCamera);
    for (const auto& p : points) {
      const V3 q = rotate(camera, {p[0], p[1], p[2]});
      const double along = q[0] + camera.translation[0], line = std::abs(std::remainder(along - 0.2, 1.0));
      const bool post = posts && q[1] + camera.translation[1] < 0.9;
      const auto light = static_cast<std::uint8_t>((post ? 60.0 : line < 0.01 ? 170.0 : 120.0) * (1.0 + 0.1 * std::min(t, 3.0)));
      if (narrow && std::abs(p[0]) > 0.7F * p[2]) colors.push_back({0, 0, 0});
      else colors.push_back({light, light, light});
    }
    odometry.add_frame(points, kBaseFromCamera, t, nullptr, nullptr, &colors);
    if (k == 0) first = body;
    const Pose found = compose(first, odometry.pose());
    worst[0] = std::max(worst[0], std::abs(found.translation[0] - body.translation[0])), worst[1] = std::max(worst[1], angle_between(found, body));
  }
  std::cout << "    icp_odometry blind wall (photometric " << photometric << ", narrow color " << narrow << ", posts " << posts << ", depth check " << depth_check << "): walked " << x << " m, worst along " << worst[0] << " m, angle " << worst[1] / kDeg << " deg\n";
  return worst;
}

SRF_TEST(icp_odometry_picture_holds_a_blind_wall) {
  const auto shape = blind_wall_walk(false), picture = blind_wall_walk(true);
  CHECK(shape[0] > 0.2 || shape[1] > 4.0 * kDeg);  // 모양 (+ 복셀 색) 만으로는 못 잡는다
  CHECK(picture[0] < 0.05);
  CHECK(picture[1] < 1.0 * kDeg);
}

SRF_TEST(icp_odometry_depth_check_drops_hidden_key_points) {
  const auto off = blind_wall_walk(true, false, true), on = blind_wall_walk(true, false, true, true);
  CHECK(on[0] < 0.03 && on[1] < 2.0 * kDeg);
  CHECK(on[0] <= off[0]);
}

// 짝 거르기를 켜도 방을 걷는 자리가 나빠지지 않고, 정말 다른 짝을 쓴다
static std::array<double, 2> filtered_walk(double normal_angle, bool edges) {
  std::mt19937 random(7);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.max_normal_angle = normal_angle, options.reject_depth_edges = edges;
  IcpOdometry odometry(options);
  const auto truth = handheld_trajectory(120, 1.0 / 30.0);
  double worst = 0.0, pairs = 0.0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    odometry.add_frame(depth_cloud(kRoom, truth[k], random, true), kBaseFromCamera, static_cast<double>(k) / 30.0);
    worst = std::max(worst, distance(compose(truth[0], odometry.pose()), truth[k]));
    pairs += odometry.correspondences() / 120.0;
  }
  std::cout << "    icp_odometry pair filters (normal " << normal_angle / kDeg << " deg, edges " << edges << "): worst " << worst << " m, pairs " << pairs << "\n";
  return {worst, pairs};
}

SRF_TEST(icp_odometry_pair_filters_keep_a_walk) {
  const auto off = filtered_walk(0.0, false), normal = filtered_walk(45.0 * kDeg, false), edges = filtered_walk(0.0, true);
  CHECK(normal[1] < off[1] && normal[1] > 0.8 * off[1]);
  CHECK(edges[1] < off[1] && edges[1] > 0.7 * off[1]);
  CHECK(normal[0] < off[0] + 0.02 && edges[0] < off[0] + 0.02);
}

// 4.5 m 앞이 막힌 복도 (앞뒤는 먼 벽만 약하게 잡는다) 에 서 있는데 사람이 3.5 → 1.7 m 로 걸어온다. 반환: 카메라가 움직였다고 본 가장 먼 거리.
// 처음엔 벽 6 m · 사람 1.3 m 까지 · 문턱 0.05 m 로 적었으나 거르기가 못 막아 (2.01 → 1.97 m) 막는 범위로 줄였다 (벽 4.5 m, 사람 1.7 m 까지, 0.15 m).
// 못 막는 범위: 끝 벽 5 m 부터 (사람이 약 2.2 m 에 왔을 때부터). 몸은 다 걸러지는데 바닥에서 30 cm 까지의 발치가 남는다: 바로 뒤가 바닥이라
// 깊이 차이가 잡음 여유 (거리 제곱) 안이다. 벽이 멀수록 벽이 약하게 잡아 이 점들에 끌려간다. 여유를 0 으로 하면 벽 6 m 는 0.33 m, 벽 8 m 는 그대로 1.8 m
static double watch_a_walker(bool reject) {
  std::mt19937 random(8);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.reject_free_space_points = reject;
  IcpOdometry odometry(options);
  const Pose body = make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_yaw(0.0));
  double worst = 0.0;
  for (int k = 0; k < 90; ++k) {
    const double t = k / 30.0, x = 3.5 - 1.1 * std::clamp(t - 1.0, 0.0, 1.64);
    Scene scene{{-1000.0, -1.2, -1.0}, {4.5, 1.2, 1000.0}, {}};
    if (t >= 1.0) scene.boxes = {{{x, -0.25, 0.0}, {x + 0.3, 0.25, 1.7}}};
    odometry.add_frame(depth_cloud(scene, body, random, true), kBaseFromCamera, t);
    worst = std::max(worst, distance(odometry.pose(), Pose{}));
  }
  std::cout << "    icp_odometry walker (reject " << reject << "): camera stood still, moved " << worst << " m\n";
  return worst;
}

SRF_TEST(icp_odometry_free_space_points_do_not_drag_the_camera) {
  CHECK(watch_a_walker(false) > 0.5);
  CHECK(watch_a_walker(true) < 0.15);  // 다 못 막는다: 0.10 m 남는다 (끄면 1.6 m)
}

// 걷는 동안 새로 보이는 벽 · 상자는 들어온 것이 아니다
SRF_TEST(icp_odometry_free_space_rejection_keeps_a_walk) {
  std::array<double, 2> worst{};
  for (const bool reject : {false, true}) {
    std::mt19937 random(7);
    IcpOdometry::Options options = on_cpu();
    options.voxel_size = 0.04, options.reject_free_space_points = reject;
    IcpOdometry odometry(options);
    const auto truth = handheld_trajectory(120, 1.0 / 30.0);
    for (std::size_t k = 0; k < truth.size(); ++k) {
      odometry.add_frame(depth_cloud(kRoom, truth[k], random, true), kBaseFromCamera, static_cast<double>(k) / 30.0);
      worst[reject ? 1 : 0] = std::max(worst[reject ? 1 : 0], distance(compose(truth[0], odometry.pose()), truth[k]));
    }
  }
  std::cout << "    icp_odometry free space rejection, handheld walk: worst " << worst[0] << " -> " << worst[1] << " m\n";
  CHECK(worst[1] < worst[0] + 0.02);
}

// rgb 0 은 검정이 아니라 "색 없음" 이다: 카메라를 따라다니는 화각 가장자리가 무늬가 되면 안 움직인 줄 안다
SRF_TEST(icp_odometry_reads_rgb_zero_as_no_color) {
  const auto narrow = blind_wall_walk(true, true);
  CHECK(narrow[0] < 0.1 && narrow[1] < 8.0 * kDeg);  // 검정으로 읽으면 0.19 m · 25° (색이 좁아 줄이 덜 보이는 만큼은 남는다)
  std::mt19937 a(6), b(6);  // 모두 rgb 0 이면 색 없는 구름과 한 비트도 다르지 않다
  IcpOdometry::Options options = on_cpu();
  options.color_noise = 0.03, options.photometric = true;
  IcpOdometry black(options), plain(options);
  for (int k = 0; k < 10; ++k) {
    const Pose body = make_pose({0.03 * k, 0.0, 1.2}, srf_engine::math::from_yaw(0.02 * k));
    const auto points = depth_cloud(kRoom, body, a, true);
    const std::vector<std::array<std::uint8_t, 3>> none(points.size(), {0, 0, 0});
    black.add_frame(points, kBaseFromCamera, 0.1 * k, nullptr, nullptr, &none), plain.add_frame(depth_cloud(kRoom, body, b, true), kBaseFromCamera, 0.1 * k);
  }
  CHECK(black.pose().rotation == plain.pose().rotation && black.pose().translation == plain.pose().translation);
}

// 카메라가 0.4 s 가려진 사이 손목이 5° 기울고 (정면 벽의 법선 둘레: 그 벽으로는 모른다) 22° 돌아, 처음 보는 옆 벽이 나타난다. 바닥은 안 보인다.
// 반환: 0.6 s 뒤의 기울기 오차 (rad)
static double tilt_after_a_blackout(bool planes, unsigned seed) {
  const Scene corner{{-30.0, -30.0, 0.0}, {1.75, 1.6, 2.5}, {}};
  std::mt19937 random(seed);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.level_to_floor = true, options.level_to_planes = planes;
  IcpOdometry odometry(options);
  const Pose start = make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_rpy(0.0, 60.0 * kDeg, 0.0));  // base = 발밑, 60° 숙이고 시작한다
  const Pose mount = compose(start, kBaseFromCamera);
  double error = 0.0;
  for (int k = 0; k < 46; ++k) {
    const double t = k / 15.0;
    if (t > 2.05 && t < 2.45) continue;
    const bool after = t > 2.2;
    const Pose body = compose(make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_yaw((after ? 68.0 : 90.0) * kDeg)),
                              make_pose({}, srf_engine::math::from_rpy(after ? 5.0 * kDeg : 0.0, (60.0 - 66.0 * std::clamp((t - 1.0) / 1.4, 0.0, 1.0)) * kDeg, 0.0)));
    odometry.add_frame(depth_cloud(corner, body, random, true), mount, t);
    const Pose found = compose(odometry.pose(), start);
    double up = 0.0;
    for (std::size_t a = 6; a < 9; ++a) up += found.rotation[a] * body.rotation[a];
    error = std::acos(std::clamp(up, -1.0, 1.0));
  }
  std::cout << "    icp_odometry blackout at a wall (planes " << planes << ", seed " << seed << "): tilt error " << error / kDeg << " deg\n";
  return error;
}

SRF_TEST(icp_odometry_walls_correct_the_tilt) {
  for (const unsigned seed : {1U, 2U, 3U}) {
    CHECK(tilt_after_a_blackout(false, seed) > 3.0 * kDeg);
    CHECK(tilt_after_a_blackout(true, seed) < 1.0 * kDeg);
  }
}

// 50° 숙이고 시작해 고개를 들면 (바닥은 좁은 띠로만 보였다) 1.2 m 앞의 벽이 시작 자세의 base 축으로는 바닥 꼴이다: 거기에 odom 을 세우면 안 된다
SRF_TEST(icp_odometry_does_not_level_to_a_wall) {
  const Scene hall{{-30.0, -30.0, 0.0}, {30.0, 1.2, 2.5}, {}};
  std::mt19937 random(1);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.level_to_floor = true;
  IcpOdometry odometry(options);
  const Pose mount = compose(make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_rpy(0.0, 50.0 * kDeg, 0.0)), kBaseFromCamera);
  int leveled = 0;
  for (int k = 0; k < 45; ++k) {
    const double t = k / 15.0;
    const Pose body = make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_rpy(0.0, (50.0 - 56.0 * std::clamp(t - 1.0, 0.0, 1.0)) * kDeg, 90.0 * kDeg));
    odometry.add_frame(depth_cloud(hall, body, random, true), mount, t);
    leveled += odometry.leveled() != nullptr;
  }
  CHECK_EQ(0, leveled);
}

// 카메라를 위로 들고 (바닥이 안 보인다) 옆으로 기울여 시작한다 — 장착은 수평 · 1.3 m 로 안다. 2 s 뒤 내려다보면 (높이 1.1 m) odom 이 중력에 맞게 서야 한다.
// 상자 위 (0.7 – 1.4 m) 는 바닥이 아니다. 반환: 세운 시각 (못 세우면 -1)
struct LevelRun {
  double at = -1.0, tilt = 0.0, height = 0.0, drift = 0.0;  // 세운 때 · 그 뒤 가장 큰 기울기 (rad) · 높이 (m) 오차, 끝 자리 오차
  double start_yaw = 0.0, start_x = 0.0, start_y = 0.0, step = 0.0;  // 처음 자리가 옮겨 간 곳, 세운 다음 장들에서 한 장에 가장 많이 간 거리
};
static LevelRun late_floor_run(bool enabled) {
  std::mt19937 random(12);
  IcpOdometry::Options options = on_cpu();
  options.level_to_floor = enabled, options.color_noise = 0.03;
  IcpOdometry odometry(options);
  const Pose assumed = compose(make_pose({0.0, 0.0, 1.3}, {0.0, 0.0, 0.0, 1.0}), kBaseFromCamera);  // base = 발밑
  LevelRun run;
  Pose first, last;
  double yaw0 = 0.0;
  for (int k = 0; k < 90; ++k) {
    const double t = 0.1 * k, look = std::clamp((t - 2.0) / 1.5, 0.0, 1.0);
    const Pose camera = make_pose({0.3 * std::sin(0.4 * t), 0.2 * std::sin(0.3 * t), 1.1}, srf_engine::math::from_rpy(6.0 * kDeg, (-32.0 + 57.0 * look) * kDeg, 0.25 * t));
    std::vector<std::array<std::uint8_t, 3>> colors;
    const auto points = depth_cloud(kRoom, camera, random, true, &colors);
    odometry.add_frame(points, assumed, t, nullptr, nullptr, &colors);
    const Pose found = compose(odometry.pose(), make_pose({0.0, 0.0, 1.3}, {0.0, 0.0, 0.0, 1.0}));  // odom 에서 본 카메라 몸
    if (k == 0) first = camera;
    if (const Pose* level = odometry.leveled()) {
      CHECK(run.at < 0.0);  // 한 번만
      const Pose eye = compose(*level, assumed);  // 첫 장의 카메라가 옮겨 간 곳
      run.at = t, run.start_yaw = yaw_of(*level), run.start_x = eye.translation[0] - assumed.translation[0], run.start_y = eye.translation[1] - assumed.translation[1];
      yaw0 = yaw_of(found) - yaw_of(camera);
    } else if (run.at >= 0.0) {
      run.step = std::max(run.step, distance(found, last));
    }
    if (run.at >= 0.0) {
      const V3 up{found.rotation[6], found.rotation[7], found.rotation[8]}, truth{camera.rotation[6], camera.rotation[7], camera.rotation[8]};  // 몸에서 본 위
      run.tilt = std::max(run.tilt, std::acos(std::clamp(up[0] * truth[0] + up[1] * truth[1] + up[2] * truth[2], -1.0, 1.0)));
      run.height = std::max(run.height, std::abs(found.translation[2] - camera.translation[2]));
      run.drift = std::abs(std::remainder(yaw_of(found) - yaw_of(camera) - yaw0, 2.0 * srf_engine::math::kPi));
    }
    last = found;
  }
  return run;
}

SRF_TEST(icp_odometry_levels_when_the_floor_is_seen_later) {
  const LevelRun run = late_floor_run(true);
  std::cout << "    icp_odometry level_to_floor: at " << run.at << " s, tilt error " << run.tilt / kDeg << " deg, height error " << run.height << " m, yaw drift " << run.drift / kDeg
            << " deg, step " << run.step << " m\n";
  CHECK(run.at > 2.0 && run.at < 5.0);
  CHECK(run.tilt < 1.5 * kDeg);
  CHECK(run.height < 0.05);
  CHECK(run.drift < 2.0 * kDeg);
  CHECK(run.step < 0.06);  // 세운 뒤로는 튀지 않는다
  CHECK(std::abs(run.start_yaw) < 1e-9 && std::abs(run.start_x) < 1e-9 && std::abs(run.start_y) < 1e-9);  // 처음 카메라 자리의 x · y 와 yaw 는 그대로
  CHECK(late_floor_run(false).at < 0.0);
}

// REP 120: 손에 든 카메라를 제자리에서 숙이고 옆으로 기울여도 발밑 (footprint) 은 그대로다 — 높이 · 기울기는 footprint → base 가 가진다
SRF_TEST(icp_odometry_node_footprint_stays_while_the_camera_tilts) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_localization::IcpOdometryNode node(context, "icp_odometry", {{"device", std::string("cpu")}, {"footprint_frame", std::string("base_footprint")}, {"start_height", 1.2}});
  srf_engine::Node monitor(context, "monitor");
  srf_tf::Buffer buffer;
  srf_tf::TransformListener listener(buffer, monitor);
  srf_tf::StaticTransformBroadcaster mount(monitor);
  srf_engine::msgs::TransformStamped camera;
  camera.header = {0.0, "base_link"};
  camera.child_frame_id = "camera_depth_optical_frame";
  camera.transform.rotation = {-0.5, 0.5, -0.5, 0.5};
  mount.send_transform(camera);
  srf_engine::msgs::Odometry odom;
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) { odom = message; });
  const Pose optical = make_pose({0.0, 0.0, 0.0}, {-0.5, 0.5, -0.5, 0.5});
  std::mt19937 random(8);
  double swing = 0.0, yaw = 0.0, base = 0.0, tilt = 0.0;
  for (int k = 0; k <= 30; ++k) {
    const double t = 0.1 * k, pitch = 25.0 * kDeg * std::sin(1.2 * t), roll = 8.0 * kDeg * std::sin(1.7 * t);
    const Pose truth = make_pose({0.0, 0.0, 1.2}, srf_engine::math::from_rpy(roll, pitch, 0.0));
    const Pose shot = compose(truth, compose(optical, inverse(kBaseFromCamera)));  // depth_cloud 는 base 앞 10 cm 에서 찍는다
    monitor.publish("camera/depth/color/points", srf_engine::make_cloud(depth_cloud(kRoom, shot, random), {}, "camera_depth_optical_frame", t));
    const auto foot = buffer.lookup_transform("odom", "base_footprint", t).transform, link = buffer.lookup_transform("odom", "base_link", t).transform;
    swing = std::max(swing, std::hypot(foot.translation.x, foot.translation.y)), yaw = std::max(yaw, std::abs(srf_engine::math::yaw_of(foot.rotation)));
    CHECK(foot.translation.z == 0.0 && foot.rotation.x == 0.0 && foot.rotation.y == 0.0);
    const Pose found = make_pose({link.translation.x, link.translation.y, link.translation.z}, link.rotation);
    base = std::max(base, distance(truth, found)), tilt = std::max(tilt, angle_between(truth, found));
  }
  std::cout << "    icp_odometry footprint: moved " << swing << " m, yaw " << yaw / kDeg << " deg, base error " << base << " m, " << tilt / kDeg << " deg\n";
  CHECK(swing < 0.03);
  CHECK(yaw < 1.0 * kDeg);
  CHECK(base < 0.03 && tilt < 1.0 * kDeg);
  CHECK_EQ(std::string("base_footprint"), odom.child_frame_id);
  CHECK(odom.pose.pose.position.z == 0.0 && odom.twist.twist.linear.z == 0.0 && odom.twist.twist.angular.x == 0.0);
}

// 넓은 책상만 내려다본다: 선 자세 (1.45 m) 에서 책상 면 (0.72 m) 이 화면을 채워도 바닥이 아니다
SRF_TEST(icp_odometry_does_not_level_to_a_desk) {
  const Scene office{{-4.0, -4.0, 0.0}, {4.0, 4.0, 2.5}, {{{0.4, -3.0, 0.0}, {3.5, 3.0, 0.72}}}};
  std::mt19937 random(13);
  IcpOdometry::Options options = on_cpu();
  options.level_to_floor = true;
  IcpOdometry odometry(options);
  int leveled = 0;
  for (int k = 0; k < 40; ++k) {
    const double t = 0.1 * k;
    odometry.add_frame(depth_cloud(office, make_pose({0.0, 0.02 * k, 1.45}, srf_engine::math::from_rpy(0.0, 15.0 * kDeg, 0.1 * std::sin(t))), random, true), kBaseFromCamera, t);
    leveled += odometry.leveled() != nullptr;
  }
  CHECK_EQ(0, leveled);
}

// 색이 없는 구름 (라이다 등) 은 color_noise 를 켜도 끈 것과 한 비트도 다르지 않다
SRF_TEST(icp_odometry_color_leaves_colorless_clouds_unchanged) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  std::vector<std::unique_ptr<srf_localization::IcpOdometryNode>> nodes;
  for (const double color_noise : {0.0, 0.03}) {
    nodes.push_back(std::make_unique<srf_localization::IcpOdometryNode>(
        context, color_noise > 0.0 ? "color" : "plain",
        std::map<std::string, srf_engine::ParamValue>{{"device", std::string("cpu")}, {"base_frame", std::string("camera")}, {"publish_tf", false},
                                                      {"ground_segmentation", true}, {"solution_remapping", true}, {"color_noise", color_noise}}));
  }
  srf_engine::Node monitor(context, "monitor");
  const auto truth = handheld_trajectory(10, 0.1);
  std::mt19937 random(6);
  for (int k = 0; k < 10; ++k) {
    auto points = depth_cloud(kRoom, truth[static_cast<std::size_t>(k)], random, true);
    for (auto& p : points) p = {p[2], -p[0], -p[1]};  // 광학 좌표 → 앞 · 왼쪽 · 위
    auto cloud = srf_engine::make_cloud(points, {}, "camera", 0.1 * k);
    cloud.fields.pop_back();  // rgb 필드를 뺀다
    monitor.publish("camera/depth/color/points", cloud);
  }
  CHECK_EQ(10u, nodes[0]->frames());
  CHECK_EQ(10u, nodes[1]->frames());
  CHECK(nodes[0]->pose().translation == nodes[1]->pose().translation);
  CHECK(nodes[0]->pose().rotation == nodes[1]->pose().rotation);
}

SRF_TEST(icp_odometry_node_keeps_publishing_through_blind_frames) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_localization::IcpOdometryNode node(context, "icp_odometry", {{"device", std::string("cpu")}});
  srf_engine::Node monitor(context, "monitor");
  srf_tf::StaticTransformBroadcaster mount(monitor);
  srf_engine::msgs::TransformStamped camera;
  camera.header = {0.0, "base_link"};
  camera.child_frame_id = "camera_depth_optical_frame";
  camera.transform.translation = {0.1, 0.0, 0.0};
  camera.transform.rotation = {-0.5, 0.5, -0.5, 0.5};
  mount.send_transform(camera);
  std::vector<srf_engine::msgs::Odometry> received;
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) { received.push_back(message); });
  const auto truth = handheld_trajectory(20, 0.1);
  std::mt19937 random(5);
  for (int k = 0; k < 20; ++k) {
    auto points = depth_cloud(kRoom, truth[static_cast<std::size_t>(k)], random);
    if (k == 6) {
      for (auto& p : points) p = {p[0] * 10.0F, p[1] * 10.0F, p[2] * 10.0F};  // 다 max_range 밖
    } else if (k == 7) {
      points.clear();  // 렌즈를 가렸다
    }
    monitor.publish("camera/depth/color/points", srf_engine::make_cloud(points, {}, "camera_depth_optical_frame", k * 0.1));
  }
  CHECK_EQ(std::size_t{20}, received.size());
  CHECK_EQ(2u, node.failures());
  if (received.size() != 20) return;
  // 못 본 첫 장은 일정 속도 (0.5 m/s 앞으로) 로 잇고, 실패가 이어지면 속도를 반씩 줄이며 공분산을 키운다
  CHECK_NEAR(0.05, received[6].pose.pose.position.x - received[5].pose.pose.position.x, 0.01);
  CHECK_NEAR(0.025, received[7].pose.pose.position.x - received[6].pose.pose.position.x, 0.01);
  CHECK(received[7].pose.covariance[0] > received[5].pose.covariance[0]);
  CHECK(received[8].pose.covariance[0] == received[5].pose.covariance[0]);
  const auto& p = received.back().pose.pose;
  const Pose found = make_pose({p.position.x, p.position.y, p.position.z}, p.orientation);
  const Pose expected = compose(inverse(truth.front()), truth.back());
  CHECK(finite(found));
  CHECK(distance(expected, found) < 0.03);  // 다시 보이면 지도에 맞춰 이어 간다
}

// RealSense 꼴 잡음 (σ = 0.005·z²) 으로 긴 홀을 5 m 걷고 제자리에서 90° 돌아 다시 걷는다.
// 잡음이 시선 방향으로만 커서 앞으로 간 만큼을 덜 재던 문제 (max_range 껍질 · 법선 기울기) 와
// odom 원점에서 먼 곳에서 돌 때 회전을 옆걸음으로 바꾸던 문제 (원점 중심 회전 선형화) 를 함께 본다
static void long_walk(double period, IcpOdometry::Options options = {}, const char* label = "") {
  const Scene hall{{-1.0, -2.0, 0.0}, {13.0, 3.0, 2.5},
                   {{{2.0, 2.2, 0.0}, {2.8, 2.9, 0.9}}, {{4.5, -1.9, 0.0}, {5.3, -1.3, 1.2}}, {{7.5, 2.0, 0.0}, {8.0, 2.9, 1.5}},
                    {{9.5, -1.9, 0.0}, {10.5, -1.4, 0.7}}, {{6.0, 0.8, 0.0}, {6.4, 1.2, 0.8}}, {{3.8, 2.3, 0.0}, {4.4, 2.9, 1.0}},
                    {{5.6, 2.4, 0.0}, {6.1, 2.9, 0.6}}}};  // 마지막 둘: 돌고 나서 마주 보는 벽이 맨벽이면 벽을 따라가는 방향이 안 보인다
  const double kPeriod = period;
  std::vector<Pose> truth;
  double x = 0.0, y = 0.0, yaw = 0.0;
  for (int k = 0; k < static_cast<int>(std::lround(14.0 / period)); ++k) {
    const double t = k * kPeriod;
    if (t < 10.0) x += 0.5 * kPeriod;                                // 5 m 앞으로
    else if (t < 11.6) yaw += 56.25 * kDeg * kPeriod;                // 제자리 90° 왼쪽
    else y += 0.5 * kPeriod;                                        // 다시 걷는다
    const double roll = 1.5 * kDeg * std::sin(2.0 * t), pitch = 2.0 * kDeg * std::sin(3.1 * t);
    truth.push_back(make_pose({x, y, 1.3 + 0.02 * std::sin(4.8 * t)}, srf_engine::math::from_rpy(roll, pitch, yaw)));
  }
  std::mt19937 random(11);
  IcpOdometry odometry(on_cpu(options));
  int failures = 0;
  double path = 0.0, worst = 0.0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (!odometry.add_frame(depth_cloud(hall, truth[k], random, true), kBaseFromCamera, k * kPeriod)) ++failures;
    if (k > 0) path += distance(truth[k], truth[k - 1]);
    worst = std::max(worst, distance(compose(inverse(truth.front()), truth[k]), odometry.pose()));
  }
  const Pose expected = compose(inverse(truth.front()), truth.back());
  const double error = distance(expected, odometry.pose());
  const double yaw_error = std::abs(std::remainder(yaw_of(odometry.pose()) - yaw_of(expected), 2.0 * srf_engine::math::kPi));
  double tilt = 0.0;  // 기울기 오차 (roll · pitch, yaw 빼고)
  {
    const Pose d = compose(inverse(expected), odometry.pose());
    tilt = std::acos(std::clamp(d.rotation[8], -1.0, 1.0));
  }
  std::cout << "    icp_odometry realsense noise " << label << "(" << 1.0 / period << " Hz): path " << path << " m, end error " << error << " m (" << 100.0 * error / path << " %), worst " << worst
            << " m, height " << odometry.pose().translation[2] - expected.translation[2] << " m, tilt " << tilt / kDeg << " deg, yaw error " << yaw_error / kDeg << " deg, failures " << failures
            << "\n";
  CHECK_EQ(0, failures);
  CHECK(error < 0.03 * path);
  CHECK(worst < 0.3);
  CHECK(std::abs(odometry.pose().translation[2] - expected.translation[2]) < 0.1);
  CHECK(yaw_error < 3.0 * kDeg);
  CHECK(tilt < 2.0 * kDeg);
}

SRF_TEST(icp_odometry_tracks_a_long_walk_with_realsense_depth_noise) { long_walk(0.1); }
SRF_TEST(icp_odometry_tracks_a_long_walk_at_realsense_rate) { long_walk(1.0 / 5.5); }

// LeGO-LOAM 두 단계 (바닥 → z · roll · pitch, 나머지 → x · y · yaw), 평바닥 기준, GenZ-ICP 섞기 — 켜도 같은 기준을 지킨다
SRF_TEST(icp_odometry_long_walk_with_ground_segmentation) {
  // 손에 든 카메라: 돌고 나서 맨벽만 보이는 동안에도 손이 기울어진다 → hold_tilt = false (6 자유도로 잇는다)
  IcpOdometry::Options options;
  options.ground_segmentation = true;
  options.hold_tilt = false;
  long_walk(1.0 / 5.5, options, "ground ");
  options.flat_floor = true;
  long_walk(1.0 / 5.5, options, "ground + flat floor ");
}
SRF_TEST(icp_odometry_long_walk_with_adaptive_weight) {
  IcpOdometry::Options options;
  options.adaptive_weight = true;
  long_walk(1.0 / 5.5, options, "adaptive weight ");
}

// Kinematic-ICP 모드: 바닥을 구르는 로봇 (카메라 높이 0.3 m) 이 바퀴 odom (앞뒤 6 % 크게, 돌기 5 % 작게 잰다) 을 받는다.
// Kinematic-ICP 의 β = 1 / 평균 잔차² 는 깊이 카메라처럼 잔차가 작으면 커서 앞뒤 (d) 는 바퀴를 거의 그대로 믿고, 돌기 (θ) 는 ICP 가 고친다.
// 앞뒤가 안 보이는 복도에서도 앞뒤를 바퀴가 잡는다. 반환: 끝 위치 오차, yaw_error: 끝 yaw 오차 (바퀴만 쓴 값은 wheel_*)
static double wheel_run(const Scene& scene, IcpOdometry::MotionModel model, double turn, double* wheel_error, double* yaw_error = nullptr,
                        double* wheel_yaw_error = nullptr) {
  IcpOdometry::Options options;
  options.motion_model = model;
  IcpOdometry odometry(on_cpu(options));
  std::mt19937 random(13);
  constexpr double kPeriod = 0.1;
  double x = -1.5, y = -0.8, yaw = 0.0, wx = 0.0, wy = 0.0, wyaw = 0.0;
  Pose first, truth, wheel, last_wheel;
  for (int k = 0; k < 50; ++k) {
    const double rate = (k >= 15 && k < 35) ? turn : 0.0;  // 1.5 s 곧게, 2 s 돌며, 1.5 s 곧게
    if (k > 0) {
      x += 0.4 * kPeriod * std::cos(yaw), y += 0.4 * kPeriod * std::sin(yaw), yaw += rate * kPeriod;
      wx += 1.06 * 0.4 * kPeriod * std::cos(wyaw), wy += 1.06 * 0.4 * kPeriod * std::sin(wyaw), wyaw += 0.95 * rate * kPeriod;
    }
    truth = make_pose({x, y, 0.3}, srf_engine::math::from_yaw(yaw));
    wheel = make_pose({wx, wy, 0.0}, srf_engine::math::from_yaw(wyaw));
    if (k == 0) first = truth;
    const Pose motion = compose(inverse(last_wheel), wheel);
    odometry.add_frame(depth_cloud(scene, truth, random), kBaseFromCamera, k * kPeriod, k > 0 ? &motion : nullptr);
    last_wheel = wheel;
  }
  const Pose expected = compose(inverse(first), truth);
  if (wheel_error != nullptr) *wheel_error = distance(expected, wheel);
  if (yaw_error != nullptr) *yaw_error = std::abs(std::remainder(yaw_of(odometry.pose()) - yaw_of(expected), 2.0 * srf_engine::math::kPi));
  if (wheel_yaw_error != nullptr) *wheel_yaw_error = std::abs(std::remainder(yaw_of(wheel) - yaw_of(expected), 2.0 * srf_engine::math::kPi));
  return distance(expected, odometry.pose());
}

SRF_TEST(icp_odometry_wheel_motion_model) {
  double wheel_error = 0.0, yaw = 0.0, wheel_yaw = 0.0;
  const double room = wheel_run(kRoom, IcpOdometry::MotionModel::wheel, 30.0 * kDeg, &wheel_error, &yaw, &wheel_yaw);
  const Scene corridor{{-1000.0, -1.0, 0.0}, {1000.0, 1.0, 2.5}, {}};
  double corridor_wheel = 0.0;
  const double along_wheel = wheel_run(corridor, IcpOdometry::MotionModel::wheel, 0.0, &corridor_wheel);
  const double along_constant = wheel_run(corridor, IcpOdometry::MotionModel::constant_velocity, 0.0, nullptr);
  std::cout << "    icp_odometry wheel: room end error " << room << " m, yaw " << yaw / kDeg << " deg (wheel alone " << wheel_error << " m, "
            << wheel_yaw / kDeg << " deg), corridor " << along_wheel << " m (wheel alone " << corridor_wheel << ", constant velocity " << along_constant << ")\n";
  CHECK(yaw < 0.2 * wheel_yaw);           // 방: 돌기는 ICP 가 고친다
  CHECK(room < wheel_error);
  CHECK(along_constant > 1.0);            // 복도: 일정 속도만으로는 앞뒤를 잃는다
  CHECK(along_wheel < 1.5 * corridor_wheel);  // 복도: 안 보이는 앞뒤는 바퀴를 따른다 (Ω = diag(β, 0))
  // 바퀴 모드는 바퀴 상대 이동 없이 (첫 장 다음) 못 맞춘다
  IcpOdometry::Options options;
  options.motion_model = IcpOdometry::MotionModel::wheel;
  IcpOdometry odometry(on_cpu(options));
  std::mt19937 random(1);
  const Pose start = make_pose({-1.0, -0.5, 0.3}, srf_engine::math::from_yaw(0.3));
  CHECK(odometry.add_frame(depth_cloud(kRoom, start, random), kBaseFromCamera, 0.0));
  CHECK(!odometry.add_frame(depth_cloud(kRoom, start, random), kBaseFromCamera, 0.1));
}

// 360° 회전 라이다 (Mid-360 꼴: 한 장 0.1 s 에 한 바퀴, 고도 -7° ~ 52° 16 줄, 거리 σ 1 cm) 를 들고 1 m/s 로 걸으며 90°/s 로 돈다.
// 점마다 그 시각의 자세에서 쏘니 한 장 안에서 9° · 10 cm 번진다 → continuous_time (CT-ICP) 이 시작 · 끝 자세로 풀어야 한다
// tilt_out: 끝 자세 높이 오차 (m) 와 기울기 (rad, 진실은 수평) 중 큰 쪽을 [z, tilt] 로
static double lidar_run(bool continuous, double* path_out, const std::string& device = "cpu", std::string* chosen = nullptr, bool ground = false,
                        std::array<double, 2>* tilt_out = nullptr) {
  IcpOdometry::Options options;
  options.device = device;
  options.ground_segmentation = ground;
  options.depth_filter_angle = 0.0;
  options.depth_noise = 0.0;
  options.max_range = 20.0, options.local_map_radius = 25.0;
  options.voxel_size = 0.2;  // 라이다는 줄 사이가 넓다 (3 m 에서 20 cm): 깊이 카메라처럼 5 cm 칸이면 칸 안이 한 줄 (선) 이라 법선이 안 정해진다
  options.continuous_time = continuous;
  IcpOdometry odometry(options);
  if (chosen != nullptr) *chosen = odometry.device();
  const Pose base_from_lidar = make_pose({0.0, 0.0, 0.12}, srf_engine::math::from_rpy(0.0, 30.0 * kDeg, 0.0));  // 시뮬 handheld_lidar 처럼 앞으로 30° 숙여 바닥도 본다
  const auto base_at = [](double time) {  // 0.5 s 서 있다가 (첫 장들은 안 번진다) 0.8 m/s 로 걸으며 90°/s 로 돈다 (반지름 0.5 m 원)
    const double t = std::max(0.0, time - 0.5);
    const double yaw = 90.0 * kDeg * t;
    return make_pose({-0.5 + 1.0 * std::sin(yaw) / (90.0 * kDeg) * 0.8, -0.3 + 1.0 * (1.0 - std::cos(yaw)) / (90.0 * kDeg) * 0.8, 1.3},
                     srf_engine::math::from_yaw(yaw));
  };
  std::mt19937 random(17);
  std::normal_distribution<double> noise(0.0, 0.01);
  constexpr double kScan = 0.1;
  constexpr int kColumns = 1250, kRings = 16;
  double path = 0.0;
  constexpr int kFrames = 35;
  for (int k = 0; k < kFrames; ++k) {
    std::vector<std::array<float, 3>> points;
    std::vector<float> times;
    for (int c = 0; c < kColumns; ++c) {
      const double tau = kScan * c / kColumns;
      const Pose sensor = compose(base_at(k * kScan + tau), base_from_lidar);
      const double azimuth = 2.0 * srf_engine::math::kPi * c / kColumns;
      for (int ring = 0; ring < kRings; ++ring) {
        const double elevation = (-7.0 + 59.0 * ring / (kRings - 1)) * kDeg;
        const V3 dir{std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
        const double range = cast(kRoom, sensor.translation, rotate(sensor, dir));
        if (range > 20.0) continue;
        const double r = range + noise(random);
        points.push_back({static_cast<float>(dir[0] * r), static_cast<float>(dir[1] * r), static_cast<float>(dir[2] * r)});
        times.push_back(static_cast<float>(tau));
      }
    }
    odometry.add_frame(points, base_from_lidar, k * kScan, nullptr, &times);
    if (k > 0) path += distance(base_at(k * kScan), base_at((k - 1) * kScan));
  }
  *path_out = path;
  // 수평 오차 (pose() = 장 시작 = 구름 시각 자세). 높이 · 기울기는 둘 다 같이 조금 흐른다 (천장 없는 방 · 성긴 줄) — 왜곡 풀기와 무관
  const Pose expected = compose(inverse(base_at(0.0)), base_at((kFrames - 1) * kScan));
  const auto& r = odometry.pose().rotation;
  if (tilt_out != nullptr) *tilt_out = {std::abs(odometry.pose().translation[2] - expected.translation[2]), std::max(std::abs(std::asin(-r[6])), std::abs(std::atan2(r[7], r[8])))};
  return std::hypot(expected.translation[0] - odometry.pose().translation[0], expected.translation[1] - odometry.pose().translation[1]);
}

SRF_TEST(icp_odometry_continuous_time_deskews_a_spinning_lidar) {
  double path = 0.0;
  const double rigid = lidar_run(false, &path);
  const double continuous = lidar_run(true, &path);
  std::cout << "    icp_odometry spinning lidar (0.8 m/s, 90°/s): path " << path << " m, horizontal end error rigid " << rigid << " m, continuous time "
            << continuous << " m\n";
  CHECK(continuous < 0.01 * path);
  CHECK(continuous < 0.5 * rigid);
}

// CT + LeGO-LOAM 1 단계: 왜곡 푼 바닥으로 z · roll · pitch 를 시작 · 끝에 같이 고친다. 수평은 CT 만큼, 기울기는 더 나쁘지 않아야 한다
// (벤치 라이다 녹화에서는 CT 만보다 나빴다 — README)
SRF_TEST(icp_odometry_continuous_time_with_ground_segmentation) {
  double path = 0.0;
  std::array<double, 2> ct{}, ct_ground{};
  const double horizontal = lidar_run(true, &path, "cpu", nullptr, false, &ct);
  const double horizontal_ground = lidar_run(true, &path, "cpu", nullptr, true, &ct_ground);
  std::cout << "    icp_odometry spinning lidar CT: 수평 " << horizontal << " m, z " << ct[0] << " m, 기울기 " << ct[1] / kDeg << "° | CT + ground: 수평 "
            << horizontal_ground << " m, z " << ct_ground[0] << " m, 기울기 " << ct_ground[1] / kDeg << "°\n";
  CHECK(horizontal_ground < 0.01 * path);
  CHECK(ct_ground[1] <= ct[1]);
}

// GPU (OpenCL) 짝 찾기가 cpu 와 같은 답을 내는지. GPU 가 없거나 OpenCL 없이 빌드됐으면 건너뛴다.
// GPU 는 float 로 찾고 못 가르는 점 (맞수 · gate · 복셀 경계) 은 cpu 가 double 로 다시 찾으므로 짝이 같고, 잔차 · 가중 · 합은 cpu 와 같은
// double 코드라 장마다 자세가 비트까지 같아야 한다 (예전 float 짝은 드물게 갈려 깨지기 쉬운 녹화에서 odom 을 갈라 놓았다)
// local_map_radius 5 m: 먼 벽 칸이 계속 지워지고 다시 들어온다 (GPU 지도의 지우기 · 빈 자리 다시 쓰기)
static void gpu_lockstep(double radius, const std::string& label, IcpOdometry::Options options = {}, double limit = 0.01) {
  options.local_map_radius = radius;
  options.device = "auto";
  IcpOdometry cpu(on_cpu(options)), gpu(options);
  constexpr int kFrames = 30;
  const auto truth = handheld_trajectory(kFrames, 0.1);
  std::mt19937 random(5);
  double run = 0.0, path = 0.0;
  for (int k = 0; k < kFrames; ++k) {
    std::vector<std::array<std::uint8_t, 3>> colors;
    const auto cloud = depth_cloud(kRoom, truth[static_cast<std::size_t>(k)], random, true, &colors);
    CHECK(cpu.add_frame(cloud, kBaseFromCamera, 0.1 * k, nullptr, nullptr, &colors));
    CHECK(gpu.add_frame(cloud, kBaseFromCamera, 0.1 * k, nullptr, nullptr, &colors));
    double d = distance(cpu.pose(), gpu.pose());
    for (int i = 0; i < 9; ++i) d = std::max(d, std::abs(cpu.pose().rotation[i] - gpu.pose().rotation[i]));
    run = std::max(run, d);
    if (k > 0) path += distance(truth[static_cast<std::size_t>(k)], truth[static_cast<std::size_t>(k - 1)]);
  }
  const double gpu_error = distance(compose(inverse(truth.front()), truth.back()), gpu.pose());
  std::cout << "    icp_odometry GPU " << gpu.device() << " " << label << ": " << kFrames << " 장 cpu 와 최대 차 " << run
            << " m, GPU 끝 오차 " << 100.0 * gpu_error / path << " %\n";
  CHECK(run == 0.0);
  CHECK(gpu_error < limit * path);
}

SRF_TEST(icp_odometry_gpu_matches_cpu) {
  IcpOdometry::Options probe;
  probe.device = "auto";
  const std::string device = IcpOdometry(probe).device();
  if (device.rfind("cpu", 0) == 0) {
    std::cout << "    icp_odometry GPU: 건너뜀 (" << device << ")\n";
    return;
  }
  gpu_lockstep(10.0, "방");
  gpu_lockstep(5.0, "지도 반지름 5 m");
  IcpOdometry::Options colored;
  colored.ground_segmentation = colored.solution_remapping = true, colored.color_noise = 0.03;
  gpu_lockstep(10.0, "풀이 다시 맞추기 + 색", colored, 0.03);  // hold_tilt: 손이 기우는 만큼 어긋난다 (바닥 두 단계만 켜도 1.6 %)
  double lidar_path = 0.0;
  std::string chosen;
  const double lidar_cpu = lidar_run(true, &lidar_path);
  const double lidar_gpu = lidar_run(true, &lidar_path, "auto", &chosen);
  std::cout << "    icp_odometry GPU 라이다 연속 시간 수평 오차 cpu " << lidar_cpu << " m, GPU " << lidar_gpu << " m\n";
  CHECK(chosen == device);
  CHECK(lidar_gpu == lidar_cpu);
}

// ── 자이로 (enable_imu_fusion) ──
// 3 초 가만히 (손 떨림 1°) 든 뒤 움직인다. 폰: 비스듬히 묶였고 bias 가 있고, 준 각도가 2° · 시각이 10 ms 틀렸다
struct Phone {
  Pose mount = make_pose({}, srf_engine::math::from_rpy(40.0 * kDeg, -20.0 * kDeg, 65.0 * kDeg));
  V3 bias{0.010, -0.008, 0.006};
  double late = 0.01;
  // 이 시각에 잰 회전 속도 (폰 축)
  template <typename Truth>
  V3 rate(const Truth& truth, double t) const {
    const Pose d = compose(inverse(compose(truth(t - 0.002), mount)), compose(truth(t + 0.002), mount));
    return {(d.rotation[7] - d.rotation[5]) / 0.008 + bias[0], (d.rotation[2] - d.rotation[6]) / 0.008 + bias[1], (d.rotation[3] - d.rotation[1]) / 0.008 + bias[2]};
  }
};
struct GyroRun {
  double worst = 0.0, yaw = 0.0;  // 처음에서 본 가장 큰 자리 오차 (m) · 끝 방향 오차 (rad)
  IcpOdometry::GyroState state;
  Pose last;
  int used = 0, blind = 0;
};
// quiet_from – quiet_to 초의 표본은 안 온다
template <typename Truth>
static GyroRun gyro_run(const Scene& scene, const Truth& truth, double seconds, bool fusion, double quiet_from = 1e9, double quiet_to = 1e9, const Phone& phone = {},
                        double bias_sigma = IcpOdometry::Options{}.gyro_bias_sigma) {
  std::mt19937 random(8);
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.imu_fusion = fusion, options.gyro_bias_sigma = bias_sigma;
  IcpOdometry odometry(options);
  odometry.set_imu_mount(compose(phone.mount, make_pose({}, srf_engine::math::from_rpy(0.0, 2.0 * kDeg, 0.0))));
  GyroRun out;
  double next = -0.05;
  for (int k = 0; k < static_cast<int>(15.0 * seconds); ++k) {
    const double t = k / 15.0;
    for (; next < t + 0.05; next += 0.01)
      if (next < quiet_from || next > quiet_to) odometry.add_imu(next + phone.late, phone.rate(truth, next));
    odometry.add_frame(depth_cloud(scene, truth(t), random, true), kBaseFromCamera, t);
    const Pose expected = compose(inverse(truth(0.0)), truth(t));
    out.worst = std::max(out.worst, distance(expected, odometry.pose()));
    out.yaw = std::remainder(yaw_of(odometry.pose()) - yaw_of(expected), 2.0 * srf_engine::math::kPi);
    out.state = odometry.gyro(), out.used += out.state.used, out.blind += odometry.degenerate(), out.last = odometry.pose();
  }
  return out;
}
const auto standing_then_turning = [](double t) {  // 긴 맨벽 둘 사이에서 제자리 한 바퀴 (0.8 rad/s)
  return make_pose({0.0, 0.0, 1.3}, srf_engine::math::from_rpy(1.0 * kDeg * std::sin(5.0 * t), 1.0 * kDeg * std::sin(3.7 * t), 0.8 * std::clamp(t - 3.0, 0.0, 7.85)));
};
const Scene kHall{{-30.0, -1.2, 0.0}, {30.0, 2.6, 2.5}, {{{4.0, 1.8, 0.0}, {4.6, 2.6, 1.2}}, {{-4.5, -1.2, 0.0}, {-3.9, -0.6, 0.9}}}};

SRF_TEST(icp_odometry_gyro_holds_a_spin_past_bare_walls) {
  const GyroRun plain = gyro_run(kHall, standing_then_turning, 11.5, false), gyro = gyro_run(kHall, standing_then_turning, 11.5, true);
  const Phone phone;
  double bias_error = 0.0;
  for (int a = 0; a < 3; ++a) bias_error = std::max(bias_error, std::abs(gyro.state.bias[a] - phone.bias[a]));
  const double mount_error = angle_between(phone.mount, Pose{gyro.state.mount, {}});
  std::cout << "    icp_odometry gyro spin: worst " << plain.worst << " → " << gyro.worst << " m, yaw " << plain.yaw / kDeg << " → " << gyro.yaw / kDeg << " deg, bias error " << bias_error
            << " rad/s, mount 2 → " << mount_error / kDeg << " deg, late " << 1e3 * gyro.state.late << " ms (truth 10)\n";
  CHECK(gyro.used > 100);
  CHECK(gyro.worst < 0.25);
  CHECK(gyro.worst < 0.7 * plain.worst);
  CHECK(std::abs(gyro.yaw) < 2.5 * kDeg);
  CHECK(bias_error < 0.003);
  CHECK(mount_error < 1.5 * kDeg);
  CHECK(std::abs(gyro.state.late - 0.010) < 0.005);
}

SRF_TEST(icp_odometry_gyro_bias_can_be_held) {  // gyro_bias_sigma: 기본은 배우고, 묶으면 안 배운다
  srf_engine::Context context;
  srf_localization::IcpOdometryNode node(context, "icp_odometry");
  CHECK_EQ(0.02, std::get<double>(node.get_parameter("gyro_bias_sigma")));
  Phone clean;  // 영점을 스스로 뺀 폰
  clean.bias = {};
  const auto norm = [](const V3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
  const GyroRun held = gyro_run(kHall, standing_then_turning, 11.5, true, 1e9, 1e9, clean, 0.0001), wrong = gyro_run(kHall, standing_then_turning, 11.5, true, 1e9, 1e9, {}, 0.0001);
  std::cout << "    icp_odometry gyro bias held: learnt " << norm(held.state.bias) << " rad/s, yaw " << held.yaw / kDeg << " deg; phone with a bias of " << norm(Phone{}.bias) << ": learnt " << norm(wrong.state.bias)
            << ", yaw " << wrong.yaw / kDeg << " deg\n";
  CHECK(held.used > 100);
  CHECK(norm(held.state.bias) < 0.0003);
  CHECK(std::abs(held.yaw) < 2.5 * kDeg);
  CHECK(norm(wrong.state.bias) < 0.001);  // 진짜 영점이 있어도 안 배운다 (그래서 그런 기기에는 묶지 않는다)
}

SRF_TEST(icp_odometry_without_gyro_samples_is_unchanged) {
  const GyroRun plain = gyro_run(kRoom, standing_then_turning, 6.0, false), silent = gyro_run(kRoom, standing_then_turning, 6.0, true, -1.0);
  CHECK_EQ(0, silent.used);
  CHECK(plain.last.rotation == silent.last.rotation);  // 비트까지
  CHECK(plain.last.translation == silent.last.translation);
}

SRF_TEST(icp_odometry_gyro_survives_a_gap) {
  const GyroRun gap = gyro_run(kRoom, standing_then_turning, 11.5, true, 5.0, 7.0);
  std::cout << "    icp_odometry gyro gap: worst " << gap.worst << " m, yaw " << gap.yaw / kDeg << " deg, used " << gap.used << "\n";
  CHECK(gap.used > 60);
  CHECK(gap.worst < 0.1);
  CHECK(std::abs(gap.yaw) < 2.5 * kDeg);
}

// 카메라를 책상에 세워 두고 앞에서 얼굴이 좌우로 움직인다 (6 초까지). 그 뒤 손으로 앞으로 0.5 m 옮긴다 (2 초, 손 떨림 0.5°), 다시 멈춘다
struct RestRun {
  double dragged = 0.0, moving = 0.0, end = 0.0;  // 멈춘 동안 간 거리 · 옮기는 동안 가장 큰 오차 · 끝 오차 (m)
  int held = 0, held_moving = 0;                  // 붙든 장 · 그중 옮기는 동안
};
static RestRun rest_run(bool zero_velocity, bool gravity = true) {
  std::mt19937 random(8);
  std::normal_distribution<double> gyro_noise(0.0, 0.003), accel_noise(0.0, 0.03);  // 책상 위 아이폰만큼
  IcpOdometry::Options options = on_cpu();
  options.voxel_size = 0.04, options.imu_fusion = true, options.zero_velocity_update = zero_velocity;
  IcpOdometry odometry(options);
  const Phone phone;
  odometry.set_imu_mount(phone.mount);
  const auto truth = [](double t) {
    const double s = std::clamp((t - 6.0) / 2.0, 0.0, 1.0), shake = s > 0.0 && s < 1.0 ? 0.5 * kDeg : 0.0;
    return make_pose({0.5 * s * s * (3.0 - 2.0 * s), 0.0, 1.3}, srf_engine::math::from_rpy(shake * std::sin(40.0 * t), shake * std::sin(31.0 * t), 0.0));
  };
  RestRun out;
  double next = -0.6;
  for (int k = 0; k < 135; ++k) {
    const double t = k / 15.0;
    for (; next < t + 0.05; next += 0.01) {
      V3 gyro = phone.rate(truth, next), pull{0.0, 0.0, gravity ? 9.81 : 0.0};
      const V3 before = truth(next - 0.005).translation, here = truth(next).translation, after = truth(next + 0.005).translation;
      for (int a = 0; a < 3; ++a) pull[a] += (before[a] - 2.0 * here[a] + after[a]) / (0.005 * 0.005);
      V3 accel = rotate(inverse(compose(truth(next), phone.mount)), pull);
      for (int a = 0; a < 3; ++a) gyro[a] += gyro_noise(random), accel[a] += accel_noise(random);
      odometry.add_imu(next + phone.late, gyro, accel);
    }
    const double side = t < 6.0 ? 0.25 * std::sin(1.5 * t) : 0.25 * std::sin(9.0);
    const Scene scene{{-3.0, -2.5, 0.0}, {3.0, 2.5, 2.5}, {{{0.9, side - 0.35, 0.6}, {1.2, side + 0.35, 1.7}}}};
    odometry.add_frame(depth_cloud(scene, truth(t), random, true), kBaseFromCamera, t);
    const double error = distance(compose(inverse(truth(0.0)), truth(t)), odometry.pose());
    if (t < 6.0) out.dragged = std::max(out.dragged, error);
    else if (t < 8.0) out.moving = std::max(out.moving, error);
    out.end = error;
    out.held += odometry.gyro().resting, out.held_moving += odometry.gyro().resting && t > 6.2 && t < 7.9;
  }
  std::cout << "    icp_odometry face (zero velocity " << zero_velocity << ", gravity " << gravity << "): standing dragged " << out.dragged << " m, carried 0.5 m worst " << out.moving << " m, end "
            << out.end << " m, held " << out.held << " / 135\n";
  return out;
}

SRF_TEST(icp_odometry_zero_velocity_holds_the_pose_while_a_face_moves) {
  const RestRun off = rest_run(false), on = rest_run(true);
  CHECK(off.dragged > 0.03);
  CHECK_EQ(0, off.held);
  CHECK(on.dragged < 1e-9);
  CHECK(on.held > 70);
  CHECK_EQ(0, on.held_moving);  // 옮기는 동안은 붙들지 않는다
  CHECK(on.moving < 0.08);
  CHECK(on.end < 0.08);
  CHECK_EQ(0, rest_run(true, false).held);  // 가속도에 중력이 없으면 (안 주는 IMU) 멈췄다고 하지 않는다
}

SRF_TEST(icp_odometry_gyro_says_what_it_cannot_see) {  // 모양 없는 복도: 앞뒤는 모른다고 하고, 잘못 잡은 속도로 끝없이 가지 않는다
  const Scene corridor{{-1000.0, -1.0, 0.0}, {1000.0, 1.0, 2.5}, {}};
  const GyroRun run = gyro_run(corridor, [](double t) { return make_pose({0.0, 0.0, 1.2}, srf_engine::math::from_yaw(10.0 * kDeg * std::sin(std::max(0.0, t - 3.0)))); }, 14.0, true);
  std::cout << "    icp_odometry gyro corridor: worst " << run.worst << " m, yaw " << run.yaw / kDeg << " deg, blind " << run.blind << " / " << run.used << "\n";
  CHECK(run.blind > run.used / 2);
  CHECK(run.worst < 1.5);
}

SRF_TEST(icp_odometry_node_reads_the_gyro) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  srf_localization::IcpOdometryNode node(context, "icp_odometry", {{"device", std::string("cpu")}, {"enable_imu_fusion", true}, {"imu_time_offset", 0.01}});
  srf_engine::Node monitor(context, "monitor");
  srf_tf::StaticTransformBroadcaster mounts(monitor);
  const Phone phone;
  srf_engine::msgs::TransformStamped camera, imu;
  camera.header = {0.0, "base_link"}, camera.child_frame_id = "camera_depth_optical_frame";
  camera.transform.translation = {0.1, 0.0, 0.0}, camera.transform.rotation = {-0.5, 0.5, -0.5, 0.5};
  imu.header = {0.0, "base_link"}, imu.child_frame_id = "imu_link";
  imu.transform.rotation = srf_engine::math::from_rpy(40.0 * kDeg, -20.0 * kDeg, 65.0 * kDeg);
  mounts.send_transform(camera), mounts.send_transform(imu);
  int received = 0;
  double last = -1.0;
  bool ordered = true;
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& m) { ++received, ordered = ordered && m.header.stamp > last, last = m.header.stamp; });
  std::mt19937 random(9);
  double next = -0.05;
  int sent = 0;
  const auto feed = [&](double until) {
    for (; next < until; next += 0.01) {
      srf_engine::msgs::Imu m;
      m.header = {next + phone.late, "imu_link"};
      const V3 w = phone.rate(standing_then_turning, next);
      m.angular_velocity = {w[0], w[1], w[2]};
      monitor.publish("imu/data", m);
    }
  };
  for (int k = 0; k < 75; ++k, ++sent) {
    const double t = k / 15.0;
    feed(t - 0.02);  // 구름이 먼저 온다: 그 시각의 IMU 를 기다린다
    monitor.publish("camera/depth/color/points", srf_engine::make_cloud(depth_cloud(kRoom, standing_then_turning(t), random, true), {}, "camera_depth_optical_frame", t));
  }
  CHECK(received < sent);  // 마지막 구름은 아직 기다린다
  feed(5.2);
  CHECK_EQ(sent, received);
  CHECK(ordered);
  CHECK(node.gyro().used);
  // IMU 가 끊겨도 odom 은 나온다
  for (int k = 0; k < 15; ++k, ++sent) {
    const double t = 5.5 + k / 15.0;
    monitor.publish("camera/depth/color/points", srf_engine::make_cloud(depth_cloud(kRoom, standing_then_turning(t), random, true), {}, "camera_depth_optical_frame", t));
  }
  CHECK(sent - received <= 0);
  CHECK(!node.gyro().used);
}

// 구름이 푸는 것보다 빨리 와 줄이 비지 않아도 IMU 는 제때 닿는다 (전에는 구름의 줄이 빌 때까지 IMU 콜백의 차례가 안 와, 느린 PC 에서 자이로를 끝까지 안 썼다)
SRF_TEST(icp_odometry_node_hears_the_gyro_while_clouds_pile_up) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.executor_threads = 3;
  srf_engine::Context context(options);
  srf_localization::IcpOdometryNode node(context, "icp_odometry", {{"device", std::string("cpu")}, {"enable_imu_fusion", true}, {"imu_time_offset", 0.01}});
  srf_engine::Node monitor(context, "monitor");
  srf_tf::StaticTransformBroadcaster mounts(monitor);
  const Phone phone;
  srf_engine::msgs::TransformStamped camera, imu;
  camera.header = {0.0, "base_link"}, camera.child_frame_id = "camera_depth_optical_frame";
  camera.transform.translation = {0.1, 0.0, 0.0}, camera.transform.rotation = {-0.5, 0.5, -0.5, 0.5};
  imu.header = {0.0, "base_link"}, imu.child_frame_id = "imu_link";
  imu.transform.rotation = srf_engine::math::from_rpy(40.0 * kDeg, -20.0 * kDeg, 65.0 * kDeg);
  mounts.send_transform(camera), mounts.send_transform(imu);
  std::atomic<int> received{0}, with_gyro{0};
  monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& m) { ++received, with_gyro += m.header.stamp > 3.5 && node.gyro_used(); });
  std::mt19937 random(9);
  std::vector<srf_engine::msgs::PointCloud2> clouds;  // 미리 만든다: 만드는 동안 줄이 비면 밀리지 않는다
  for (int k = 0; k < 90; ++k) clouds.push_back(srf_engine::make_cloud(depth_cloud(kRoom, standing_then_turning(k / 15.0), random, true), {}, "camera_depth_optical_frame", k / 15.0));
  double next = -0.05;
  for (int k = 0; k < 90; ++k) {
    const double t = k / 15.0;
    for (; next < t + 0.05; next += 0.01) {
      srf_engine::msgs::Imu m;
      m.header = {next + phone.late, "imu_link"};
      const V3 w = phone.rate(standing_then_turning, next);
      m.angular_velocity = {w[0], w[1], w[2]};
      monitor.publish("imu/data", m);
    }
    monitor.publish("camera/depth/color/points", clouds[k]);
    for (int i = 0; i < 2000 && received < k - 9; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));  // 노드가 기다려 주는 다섯 장보다 늘 더 밀려 있게
  }
  std::cout << "    icp_odometry gyro under load: " << with_gyro << " / " << received << " frames, " << node.gyro_note() << "\n";
  CHECK(received > 70);  // 마지막 열 장쯤은 아직 줄에 있다
  CHECK(with_gyro > 25);  // 3.5 초 뒤의 37 장 가운데
}

SRF_TEST(icp_odometry_node_rejects_incomplete_config) {
  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context context(options);
  bool wheel_without_topic = false, flat_without_ground = false;
  try {
    srf_localization::IcpOdometryNode node(context, "a", {{"motion_model", std::string("wheel")}});
  } catch (const std::invalid_argument&) {
    wheel_without_topic = true;
  }
  try {
    srf_localization::IcpOdometryNode node(context, "b", {{"flat_floor", true}});
  } catch (const std::invalid_argument&) {
    flat_without_ground = true;
  }
  bool remapping_without_ground = false;
  try {
    srf_localization::IcpOdometryNode node(context, "c", {{"solution_remapping", true}});
  } catch (const std::invalid_argument&) {
    remapping_without_ground = true;
  }
  CHECK(wheel_without_topic);
  CHECK(flat_without_ground);
  CHECK(remapping_without_ground);
  bool level_with_ground = false;
  try {
    srf_localization::IcpOdometryNode node(context, "d", {{"level_to_floor", true}, {"ground_segmentation", true}});
  } catch (const std::invalid_argument&) {
    level_with_ground = true;
  }
  CHECK(level_with_ground);
  for (const std::map<std::string, srf_engine::ParamValue>& wrong : std::vector<std::map<std::string, srf_engine::ParamValue>>{
           {{"level_to_planes", true}}, {{"photometric", true}}, {{"enable_imu_fusion", true}, {"ground_segmentation", true}}, {{"enable_zero_velocity_update", true}}, {{"photometric", true}, {"color_noise", 0.03}, {"ground_segmentation", true}}}) {
    bool rejected = false;
    try {
      srf_localization::IcpOdometryNode node(context, "e" + std::to_string(wrong.size()) + wrong.begin()->first, wrong);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    CHECK(rejected);
  }
}
