// 영상 (+ IMU) odometry: 사전적분 · 야코비안 · 두 장 시작 · 크기 찾기 · 창 접기 · 그린 방에서 끝까지 · 잃어버림 → 다시 찾기 · 노드 (스위치 · 진단 · 빠진 입력)
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../src/nodes/visual_init.hpp"
#include "../src/nodes/visual_tracker.hpp"
#include "../src/nodes/visual_window.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_localization/nodes/visual_odometry_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"
#include "visual_room.hpp"

namespace {

using namespace srf_localization;
using namespace srf_localization::visual;

constexpr double kPi = 3.14159265358979323846, kGravity = 9.80665;

double angle_between(const M3& a, const M3& b) { return norm(log_so3(t(a) * b)); }

// 매끄러운 길: 사인 셋을 더한 자리와 방향. 미분은 식으로 안다
struct Path {
  std::function<Pose(double)> pose;
  [[nodiscard]] V3 velocity(double at) const { return (1.0 / 2e-4) * (pose(at + 1e-4).p - pose(at - 1e-4).p); }
  [[nodiscard]] ImuSample imu(double at, const V3& bg = {}, const V3& ba = {}) const {
    constexpr double h = 1e-3;
    const Pose a = pose(at - h), b = pose(at), c = pose(at + h);
    const V3 accel = (1.0 / (h * h)) * (a.p + c.p - 2.0 * b.p);
    return {at, (1.0 / (2.0 * h)) * log_so3(t(a.r) * c.r) + bg, t(b.r) * (accel + V3{0, 0, kGravity}) + ba};
  }
};

Path wavy() {
  return {[](double s) {
    return Pose{exp_so3({0.0, 0.0, 0.5 * std::sin(0.7 * s)}) * exp_so3({0.1 * std::sin(2.1 * s), 0.12 * std::sin(1.7 * s + 0.4), 0.0}),
                {0.6 * s + 0.05 * std::sin(3.0 * s), 0.3 * std::sin(0.9 * s), 0.04 * std::sin(9.0 * s)}};
  }};
}

Preintegration between(const Path& path, double from, double to, const V3& bias_g, const V3& bias_a, const V3& guess_g = {}, const V3& guess_a = {}, double rate = 200.0) {
  Preintegration pre(guess_g, guess_a);
  const int n = static_cast<int>(std::lround((to - from) * rate));
  for (int i = 0; i < n; ++i) {
    const double a = from + (to - from) * i / n, b = from + (to - from) * (i + 1) / n;
    const auto x = path.imu(a, bias_g, bias_a), y = path.imu(b, bias_g, bias_a);
    pre.add(x.gyro, x.accel, y.gyro, y.accel, b - a, ImuNoise{});
  }
  return pre;
}

}  // namespace

SRF_TEST(visual_preintegration_matches_the_true_motion) {
  const Path path = wavy();
  const Preintegration pre = between(path, 1.0, 1.5, {}, {});
  const Pose a = path.pose(1.0), b = path.pose(1.5);
  const V3 g{0, 0, -kGravity}, va = path.velocity(1.0), vb = path.velocity(1.5);
  CHECK_NEAR(0.5, pre.dt, 1e-9);
  CHECK(angle_between(pre.r, t(a.r) * b.r) < 1e-4);
  CHECK(norm(pre.v - t(a.r) * (vb - va - 0.5 * g)) < 1e-3);
  CHECK(norm(pre.p - t(a.r) * (b.p - a.p - 0.5 * va - 0.125 * g)) < 1e-3);
}

SRF_TEST(visual_preintegration_bias_jacobians_match_integrating_again) {
  const Path path = wavy();
  const V3 dg{0.004, -0.003, 0.005}, da{0.05, 0.04, -0.03};
  const Preintegration at_zero = between(path, 0.0, 0.5, {}, {});
  Preintegration again = at_zero;
  again.repropagate(dg, da, ImuNoise{});
  const auto d = at_zero.corrected(dg, da);
  // 1 차 고침의 오차는 고친 양의 제곱 크기여야 한다
  CHECK(angle_between(d.r, again.r) < 0.02 * angle_between(at_zero.r, again.r));
  CHECK(norm(d.v - again.v) < 0.02 * norm(at_zero.v - again.v));
  CHECK(norm(d.p - again.p) < 0.02 * norm(at_zero.p - again.p));
}

SRF_TEST(visual_preintegration_remembers_a_gap_when_integrated_again) {
  Preintegration pre = between(wavy(), 0.0, 0.2, {}, {});
  pre.broken = true;
  pre.repropagate({0.01, 0.0, 0.0}, {0.1, 0.0, 0.0}, ImuNoise{});
  CHECK(pre.broken);  // 지우면 끊긴 사이가 "움직이지 않았다" 는 항이 된다
}

SRF_TEST(visual_preintegration_covariance_matches_repeated_noise) {
  // 같은 길에 잡음을 달리해 400 번 쌓은 퍼짐 = 식의 공분산
  const Path path = wavy();
  ImuNoise noise;
  noise.gyro = 0.002, noise.accel = 0.02;
  std::mt19937 random(3);
  std::normal_distribution<double> unit_normal;
  const double h = 0.005;
  std::vector<ImuSample> clean;
  for (int i = 0; i <= 100; ++i) clean.push_back(path.imu(i * h));
  Preintegration exact;
  for (int i = 0; i < 100; ++i) exact.add(clean[i].gyro, clean[i].accel, clean[i + 1].gyro, clean[i + 1].accel, h, noise);
  std::array<double, 9> sum{};
  constexpr int runs = 400;
  for (int run = 0; run < runs; ++run) {
    Preintegration noisy;
    for (int i = 0; i < 100; ++i) {
      V3 ng, na;
      for (int k = 0; k < 3; ++k) ng[k] = noise.gyro / std::sqrt(h) * unit_normal(random), na[k] = noise.accel / std::sqrt(h) * unit_normal(random);
      noisy.add(clean[i].gyro + ng, clean[i].accel + na, clean[i + 1].gyro + ng, clean[i + 1].accel + na, h, noise);
    }
    const V3 dp = noisy.p - exact.p, dr = log_so3(t(exact.r) * noisy.r), dv = noisy.v - exact.v;
    for (int k = 0; k < 3; ++k) sum[k] += dp[k] * dp[k], sum[3 + k] += dr[k] * dr[k], sum[6 + k] += dv[k] * dv[k];
  }
  for (int k = 0; k < 9; ++k) {
    const double ratio = sum[k] / runs / exact.covariance[k * 10];
    CHECK(ratio > 0.75 && ratio < 1.3);
  }
}

namespace {

// keyframe 넷과 점 40 개의 창. noise: 상태를 참값에서 비튼다
Window make_window(bool inertial, double noise, std::uint32_t seed = 5) {
  const Path path = wavy();
  std::mt19937 random(seed);
  std::normal_distribution<double> normal;
  const auto jitter = [&](double s) { return V3{s * normal(random), s * normal(random), s * normal(random)}; };
  Window w;
  w.inertial = inertial;
  w.options.focal = 460.0;
  w.body_from_camera = {exp_so3({0.0, 0.0, -0.5 * kPi}) * exp_so3({-0.5 * kPi, 0.0, 0.0}), {0.05, 0.02, -0.03}};
  std::vector<Pose> truth;
  for (int i = 0; i < 4; ++i) {
    WindowFrame f;
    f.id = 10 + i, f.time = 0.4 * i;
    truth.push_back(path.pose(f.time));
    f.state.pose = {orthonormal(truth.back().r * exp_so3(jitter(0.3 * noise))), truth.back().p + jitter(noise)};
    f.state.v = path.velocity(f.time) + jitter(noise), f.state.bg = jitter(0.02 * noise), f.state.ba = jitter(noise);
    if (i > 0) f.imu = between(path, 0.4 * (i - 1), 0.4 * i, {}, {});
    w.frames.push_back(std::move(f));
  }
  w.mean_rho = 0.25;
  std::uniform_real_distribution<double> side(-0.35, 0.35), depth(2.0, 7.0);
  for (int i = 0; i < 40; ++i) {
    const V2 b{side(random), side(random)};
    const double z = depth(random);
    const V3 world = truth[0] * (w.body_from_camera * (z * V3{b[0], b[1], 1.0}));
    Landmark l;
    l.anchor = 10, l.bearing = b, l.rho = (1.0 / z) * (1.0 + noise * normal(random)), l.known = i % 4 != 0, l.floor = i % 5 == 0;
    for (int j = 1; j < 4; ++j) {
      const V3 c = inverse(truth[j] * w.body_from_camera) * world;
      l.seen.push_back({10 + j, {c[0] / c[2] + 1e-3 * noise * normal(random), c[1] / c[2] + 1e-3 * noise * normal(random)}});
    }
    w.landmarks[i] = l;
  }
  return w;
}

void nudge(State& s, int k, double by) {
  if (k < 3) s.pose.p[k] += by;
  else if (k < 6) { V3 d{}; d[k - 3] = by; s.pose.r = s.pose.r * exp_so3(d); }
  else if (k < 9) s.v[k - 6] += by;
  else if (k < 12) s.bg[k - 9] += by;
  else s.ba[k - 12] += by;
}

}  // namespace

SRF_TEST(visual_window_gradient_matches_numeric_differences) {
  for (const bool inertial : {false, true}) {
    Window w = make_window(inertial, 0.02);
    w.floor_z = -0.6, w.height = 0.55;
    // 접은 뒤의 prior 까지: 한 장을 접고, 다시 조금 비튼다
    w.anchor_gauge();
    std::vector<double> h, g;
    for (int round = 0; round < 2; ++round) {
      w.normal_equations(h, g);
      const int block = w.block(), n = static_cast<int>(w.frames.size()) * block;
      for (int i = 0; i < n; ++i) {
        const double step = i % block >= 9 && i % block < 12 ? 1e-7 : 1e-6;
        Window up = w, down = w;
        nudge(up.frames[i / block].state, i % block, step), nudge(down.frames[i / block].state, i % block, -step);
        const double numeric = -(up.cost() - down.cost()) / (2.0 * step);
        const double scale = std::sqrt(h[static_cast<std::size_t>(i) * n + i]) + 1.0;  // 이 자리에서 비용이 1 바뀌는 폭
        if (std::abs(numeric - g[i]) > 1e-3 * scale + 2e-3 * std::abs(g[i])) std::printf("       inertial %d round %d i %d: 수치 %.6g 식 %.6g\n", inertial, round, i, numeric, g[i]);
        CHECK(std::abs(numeric - g[i]) <= 1e-3 * scale + 2e-3 * std::abs(g[i]));
      }
      for (auto& [id, l] : w.landmarks) l.known = true;
      w.optimize(3), w.marginalize_front();
      for (auto& f : w.frames) nudge(f.state, 1, 0.003);  // prior 의 회전은 1 차로 본다 (야코비안 = 단위 행렬): 돌리지 않고 견준다
    }
  }
}

SRF_TEST(visual_window_recovers_the_true_poses) {
  const Path path = wavy();
  for (const bool inertial : {false, true}) {
    Window w = make_window(inertial, 0.02);
    Window clean = make_window(inertial, 0.0);
    for (auto& [id, l] : w.landmarks) l.seen = clean.landmarks[id].seen, l.bearing = clean.landmarks[id].bearing, l.floor = false;
    w.frames[0].state = clean.frames[0].state, w.frames[1].state.pose.p = clean.frames[1].state.pose.p;  // 게이지: 첫 장과 (RGB 는) 둘째 장까지의 거리
    w.anchor_gauge();
    w.optimize(30);
    for (int i = 0; i < 4; ++i) {
      const Pose truth = path.pose(0.4 * i);
      CHECK(norm(w.frames[i].state.pose.p - truth.p) < 0.005);
      CHECK(angle_between(w.frames[i].state.pose.r, truth.r) < 0.003);
    }
  }
}

SRF_TEST(visual_window_marginalized_answer_matches_solving_everything) {
  // 점들이 새 장에 안 보이는 창: 첫 장을 접으면 그 점들이 모두 prior 가 된다. 접고 푼 답 = 접지 않고 푼 답이어야 한다
  Window full = make_window(true, 0.002);
  for (auto& [id, l] : full.landmarks) l.known = l.sure = true, l.floor = false, l.seen.resize(2);
  std::array<double, 81> information{};
  for (int i = 0; i < 9; ++i) information[i * 10] = i < 3 ? 1.0 / (0.05 * 0.05) : i < 6 ? 1.0 / (0.005 * 0.005) : 1.0 / (0.05 * 0.05);
  full.anchor_inertial(information);
  for (int i = 0; i < 20; ++i) full.optimize(30);  // 한 번은 거의 안 줄면 멈춘다: 끝까지
  Window folded = full;
  folded.marginalize_front();
  CHECK_EQ(std::size_t{0}, folded.landmarks.size());
  for (auto& f : folded.frames) f.state.pose.p = f.state.pose.p + V3{0.004, -0.003, 0.002}, f.state.v = f.state.v + V3{0.01, 0.02, -0.01};
  for (int i = 0; i < 20; ++i) folded.optimize(30);
  for (std::size_t i = 0; i < folded.frames.size(); ++i) {
    CHECK(norm(folded.frames[i].state.pose.p - full.frames[i + 1].state.pose.p) < 2e-4);
    CHECK(norm(folded.frames[i].state.v - full.frames[i + 1].state.v) < 2e-3);
    CHECK(angle_between(folded.frames[i].state.pose.r, full.frames[i + 1].state.pose.r) < 2e-4);
  }
}

SRF_TEST(visual_two_views_find_the_motion_in_rooms_and_on_planes) {
  std::mt19937 random(11);
  std::uniform_real_distribution<double> side(-0.6, 0.6), one(-1.0, 1.0), depth(1.5, 7.0);
  std::normal_distribution<double> normal;
  constexpr double focal = 460.0;
  for (const bool plane : {false, true}) {
    int right = 0, among = 0;
    constexpr int kTrials = 100;
    for (int trial = 0; trial < kTrials; ++trial) {
      const V3 direction = unit({one(random), 0.4 * one(random), one(random)});
      const Pose truth{exp_so3({0.05 * one(random), 0.15 * one(random), 0.04 * one(random)}), 0.35 * direction};  // second_from_first
      const V3 normal_of_plane = unit({0.5 * one(random), 0.5 * one(random), -1.0});
      std::vector<Match> matches;
      for (int i = 0; i < 150; ++i) {
        const V3 ray{side(random), 0.6 * side(random), 1.0};
        const V3 at = (plane ? -3.0 / dot(normal_of_plane, ray) : depth(random)) * ray, b = truth * at;
        V3 seen{b[0] / b[2] + 0.4 / focal * normal(random), b[1] / b[2] + 0.4 / focal * normal(random), 1.0};
        if (i % 12 == 0) seen = {side(random), side(random), 1.0};  // 틀린 짝 8 %
        matches.push_back({ray, seen});
      }
      const auto answers = motions_between(matches, rotation_between(matches, kIdentity, focal), focal, false);
      const auto close = [&](const Motion& m) { return angle_between(m.second_from_first.r, truth.r) < 0.03 && dot(m.second_from_first.p, direction) > std::cos(0.2); };
      right += !answers.empty() && close(answers.front());
      among += std::any_of(answers.begin(), answers.end(), [&](const Motion& m) { return m.cost < 1.5 * answers.front().cost + 0.05 && close(m); });
    }
    std::printf("       %s: 가장 싼 답이 맞음 %d / 100 · 후보에 있음 %d / 100\n", plane ? "평면" : "방", right, among);
    CHECK(among >= 95);
    if (!plane) CHECK(right >= 95);  // 평면은 답이 둘이라 두 장으로는 못 가른다
  }
}

SRF_TEST(visual_inertial_alignment_finds_the_scale_and_says_when_it_cannot) {
  const Path path = wavy();
  const V3 lever{0.05, 0.02, -0.03}, bg{0.004, -0.002, 0.003}, ba{0.05, -0.03, 0.04};
  const M3 turned = exp_so3({0.2, -0.1, 0.3});  // 영상 좌표는 중력에 안 맞는다
  std::vector<InertialKey> keys;
  for (int i = 0; i < 24; ++i) {
    const Pose p = path.pose(0.2 * i);
    keys.push_back({turned * p.r, (1.0 / 2.5) * (turned * (p * lever)), i == 0 ? Preintegration() : between(path, 0.2 * (i - 1), 0.2 * i, bg, ba)});
  }
  const auto a = align_inertial(keys, lever, ImuNoise{}, kGravity, 14);
  CHECK(a.has_value());
  if (!a) return;
  std::printf("       크기 %.4f (참 2.5) σ %.2f %% · χ² %.2f\n", a->scale, 100.0 * a->scale_sigma, a->fit);
  CHECK_NEAR(2.5, a->scale, 0.03);
  CHECK(a->scale_sigma < 0.03);
  CHECK(norm(unit(a->gravity) - turned * V3{0, 0, -1}) < 0.01);
  CHECK(norm(a->bg - bg) < 0.001);
  CHECK(norm(a->v[5] - turned * path.velocity(1.0)) < 0.03);

  // 고른 빠르기로 곧게 가면 크기가 보이지 않는다: 모른다고 해야 한다
  const Path straight{[](double s) { return Pose{kIdentity, {0.7 * s, 0.0, 1.3}}; }};
  std::vector<InertialKey> steady;
  for (int i = 0; i < 24; ++i) {
    const Pose p = straight.pose(0.2 * i);
    steady.push_back({p.r, (1.0 / 2.5) * (p * lever), i == 0 ? Preintegration() : between(straight, 0.2 * (i - 1), 0.2 * i, {}, {})});
  }
  const auto unknown = align_inertial(steady, lever, ImuNoise{}, kGravity, 14);
  CHECK(!unknown || unknown->scale_sigma > 0.03);
}

// ── 그린 방에서 끝까지 ──
namespace {

constexpr int kWidth = 480, kHeight = 270;
constexpr double kFocal = 345.0;

const M3 kOptical{0, 0, 1, -1, 0, 0, 0, -1, 0};  // base_from_optical (앞을 본다)
Pose camera_mount() { return {exp_so3({0.0, 0.25, 0.0}) * kOptical, {0.07, 0.0, 0.0}}; }
Pose imu_mount() { return {exp_so3({0.4, -0.2, 0.9}), {0.0, 0.02, 0.08}}; }

// 방 안을 좌우로 오가며 둘러본다. still 초 동안은 가만히
Path stroll(double still = 0.0) {
  return {[still](double at) {
    const double x = std::max(0.0, at - still), s = x * x / (x + 0.5);  // 천천히 떼기 시작한다
    return Pose{exp_so3({0.0, 0.0, 0.4 * std::sin(0.8 * s)}) * exp_so3({0.04 * std::sin(2.1 * s), 0.05 * std::sin(1.7 * s), 0.0}),
                {-2.0 + 1.3 * std::sin(0.45 * s) + 0.02 * std::sin(5.0 * s), 0.9 * std::sin(0.7 * s), 1.3 + 0.03 * std::sin(8.0 * s)}};
  }};
}

struct Run {
  std::vector<V3> estimate, truth;
  std::vector<double> time;
};

const visual_test::Room& the_room() {
  static const visual_test::Room room;
  return room;
}

std::vector<std::uint8_t> picture(const Path& path, double at) {
  std::mt19937 random(static_cast<std::uint32_t>(std::lround(at * 1000.0)));  // 시험의 차례가 잡음을 바꾸지 않게
  return the_room().render(path.pose(at) * camera_mount(), kWidth, kHeight, kFocal, 2.0, random);
}

void prepare(VisualOdometry& vo) {
  vo.set_camera({kWidth, kHeight, kFocal, kFocal, 0.5 * kWidth, 0.5 * kHeight, {}});
  vo.set_mount({camera_mount().r, camera_mount().p}, {imu_mount().r, imu_mount().p});
}

// 몸에 붙은 IMU 의 길
Path carried(const Path& path) {
  return {[path](double at) { return path.pose(at) * imu_mount(); }};
}

// from – to 를 30 Hz 영상 · 200 Hz IMU 로. dark(t): 그때는 까만 영상, silent(t): 그때는 IMU 가 없다
Run run(VisualOdometry& vo, const Path& path, double from, double to, const std::function<bool(double)>& dark = {}, const std::function<bool(double)>& silent = {}) {
  Run out;
  const Path imu = carried(path);
  const std::vector<std::uint8_t> black(static_cast<std::size_t>(kWidth) * kHeight, 5);
  for (int frame = static_cast<int>(std::lround(from * 30.0)), sample = static_cast<int>(std::lround(from * 200.0)); frame < static_cast<int>(std::lround(to * 30.0)); ++frame) {
    const double at = frame / 30.0;
    for (; sample / 200.0 <= at + 0.005; ++sample)
      if (!silent || !silent(sample / 200.0)) {
        const auto s = imu.imu(sample / 200.0);
        vo.add_imu(s.time, s.gyro, s.accel);
      }
    const auto image = dark && dark(at) ? black : picture(path, at);
    if (!vo.add_image(at, image.data(), kWidth, kHeight, kWidth)) continue;
    out.time.push_back(at), out.estimate.push_back(vo.pose().translation), out.truth.push_back(path.pose(at).p);
  }
  return out;
}

struct Fit {
  double scale, rmse;
};
// 추정 → 참값 (yaw · 이동, 그리고 크기)
Fit fit(const Run& r, std::size_t from = 0) {
  V3 ma{}, mb{};
  const double n = static_cast<double>(r.estimate.size() - from);
  for (std::size_t i = from; i < r.estimate.size(); ++i) ma = ma + (1.0 / n) * r.estimate[i], mb = mb + (1.0 / n) * r.truth[i];
  double cosine = 0.0, sine = 0.0, xx = 0.0;
  for (std::size_t i = from; i < r.estimate.size(); ++i) {
    const V3 a = r.estimate[i] - ma, b = r.truth[i] - mb;
    cosine += a[0] * b[0] + a[1] * b[1], sine += a[0] * b[1] - a[1] * b[0], xx += dot(a, a);
  }
  const double yaw = std::atan2(sine, cosine);
  const M3 turn = exp_so3({0, 0, yaw});
  double xy = 0.0, square = 0.0;
  for (std::size_t i = from; i < r.estimate.size(); ++i) xy += dot(turn * (r.estimate[i] - ma), r.truth[i] - mb);
  const double scale = xy / xx;
  for (std::size_t i = from; i < r.estimate.size(); ++i) {
    const V3 e = scale * (turn * (r.estimate[i] - ma)) - (r.truth[i] - mb);
    square += dot(e, e) / n;
  }
  return {scale, std::sqrt(square)};
}

}  // namespace

SRF_TEST(visual_odometry_rgb_follows_the_camera_but_does_not_claim_meters) {
  VisualOdometry vo({});
  prepare(vo);
  const auto still = run(vo, stroll(1.0), 0.0, 1.0);
  CHECK(still.estimate.empty());  // 가만히 있으면 시작하지 않는다
  CHECK(vo.state() == VisualOdometry::State::starting);
  const auto r = run(vo, stroll(1.0), 1.0, 8.0);
  CHECK(r.estimate.size() > 150);
  if (r.estimate.size() < 50) return;
  const auto f = fit(r);
  std::printf("       크기 %.3f (모르는 값) · 맞춘 뒤 오차 %.3f m · keyframe %d\n", f.scale, f.rmse, vo.stats().keyframes);
  CHECK(f.rmse < 0.1);  // 움직인 폭 2.6 m. 영상만으로는 도는 동안 크기가 몇 % 흐른다
  CHECK(!vo.scale_known());
  CHECK_EQ(0, vo.stats().lost);
  CHECK(vo.points().size() > 200);
}

SRF_TEST(visual_odometry_camera_height_gives_meters) {
  VisualOdometry::Options options;
  options.camera_height = 1.3;
  VisualOdometry vo(options);
  prepare(vo);
  const auto r = run(vo, stroll(), 0.0, 8.0);
  CHECK(vo.scale_known());
  if (r.estimate.size() < 100) return;
  const auto f = fit(r, 60);
  std::printf("       크기 %.3f (참 1) · 오차 %.3f m\n", f.scale, f.rmse);
  CHECK(std::abs(f.scale - 1.0) < 0.05);
  CHECK(f.rmse < 0.05);
}

SRF_TEST(visual_odometry_with_imu_finds_meters_and_survives_an_imu_gap_and_darkness) {
  VisualOdometry::Options options;
  options.imu_fusion = true;
  VisualOdometry vo(options);
  prepare(vo);
  const auto first = run(vo, stroll(), 0.0, 9.0);
  CHECK(vo.scale_known());
  std::printf("       크기 σ %.2f %% · keyframe %d\n", 100.0 * vo.stats().scale_sigma, vo.stats().keyframes);
  // IMU 가 0.3 s 끊긴다: 영상으로 잇고, 끊겼다고 말하고, 다시 오면 그대로 간다
  bool told = false;
  const auto gap = run(vo, stroll(), 9.0, 9.4, {}, [](double at) { return at > 9.1 && at < 9.4; });
  told = vo.stats().imu_missing;
  CHECK(told);
  // 1 초 동안 까맣다: IMU 로 잇는다 (잃어버리지 않는다)
  const auto rest = run(vo, stroll(), 9.4, 14.0, [](double at) { return at > 11.0 && at < 12.0; });
  CHECK_EQ(0, vo.stats().lost);
  CHECK(!vo.stats().imu_missing);
  if (rest.estimate.size() < 100) return;
  const auto f = fit(rest);
  std::printf("       크기 %.4f (참 1) · 오차 %.3f m\n", f.scale, f.rmse);
  CHECK(std::abs(f.scale - 1.0) < 0.04);
  CHECK(f.rmse < 0.05);
}

SRF_TEST(visual_odometry_with_imu_gap_before_the_scale_is_known) {  // 끊긴 자국이 지워져 틀린 크기를 미터라고 말했다
  VisualOdometry::Options options;
  options.imu_fusion = true;
  VisualOdometry vo(options);
  prepare(vo);
  run(vo, stroll(), 0.0, 9.0, {}, [](double at) { return at > 3.0 && at < 3.3; });
  const auto r = run(vo, stroll(), 9.0, 12.0);
  CHECK(vo.scale_known());
  if (r.estimate.size() < 60) return;
  const auto f = fit(r);
  std::printf("       크기 %.4f (참 1) · 오차 %.3f m\n", f.scale, f.rmse);
  CHECK(std::abs(f.scale - 1.0) < 0.04);
  CHECK(f.rmse < 0.05);
}

SRF_TEST(visual_odometry_stops_claiming_meters_when_the_imu_is_gone) {
  VisualOdometry::Options options;
  options.imu_fusion = true;
  VisualOdometry vo(options);
  prepare(vo);
  run(vo, stroll(), 0.0, 9.0);
  CHECK(vo.scale_known());
  run(vo, stroll(), 9.0, 15.0, {}, [](double at) { return at > 9.5; });
  CHECK(!vo.scale_known());
}

SRF_TEST(visual_odometry_with_imu_survives_one_short_gap_while_standing) {  // keyframe 이 안 생기는 동안 한 번 끊긴 것을 계속 끊긴 것으로 세어 3 초 뒤 잃어버렸다
  VisualOdometry::Options options;
  options.imu_fusion = true;
  VisualOdometry vo(options);
  prepare(vo);
  const Path walk = stroll(), stop{[walk](double at) {  // 9 초부터 천천히 멈춰 선다
    const double over = std::max(0.0, at - 9.0);
    return walk.pose(at - over + 0.5 * (1.0 - std::exp(-2.0 * over)));
  }};
  run(vo, stop, 0.0, 12.0);
  CHECK(vo.scale_known());
  const auto r = run(vo, stop, 12.0, 17.0, {}, [](double at) { return at > 12.5 && at < 12.57; });
  CHECK_EQ(0, vo.stats().lost);
  CHECK(vo.scale_known());
  CHECK_EQ(std::size_t{150}, r.estimate.size());
}

SRF_TEST(visual_odometry_recognizes_the_place_after_losing_it) {
  VisualOdometry vo({});
  prepare(vo);
  const Path path = stroll();
  auto before = run(vo, path, 0.0, 6.0);
  const std::size_t first = before.time.size();
  CHECK(vo.state() == VisualOdometry::State::tracking);
  // 까매졌다가 2 초 전에 보던 곳에서 다시 보인다 (그동안 몸이 딴 데로 갔다)
  const std::vector<std::uint8_t> black(static_cast<std::size_t>(kWidth) * kHeight, 5);
  double at = 6.0;
  for (; vo.state() != VisualOdometry::State::lost && at < 7.0; at += 1.0 / 30.0) CHECK(!vo.add_image(at, black.data(), kWidth, kHeight, kWidth));
  CHECK(vo.state() == VisualOdometry::State::lost);
  for (int i = 0; i < 60; ++i, at += 1.0 / 30.0) {
    const double then = 4.0 + i / 30.0;
    const auto image = picture(path, then);
    if (vo.add_image(at, image.data(), kWidth, kHeight, kWidth)) before.time.push_back(at), before.estimate.push_back(vo.pose().translation), before.truth.push_back(path.pose(then).p);
  }
  CHECK_EQ(1, vo.stats().relocalized);
  CHECK_EQ(0, vo.stats().restarts);
  // 같은 곳을 전에 보고 낸 자세와 같아야 한다 (영상만이라 참값의 미터가 아니라 자기 단위로 견준다)
  double worst = 0.0, spread = 0.0;
  int compared = 0;
  for (std::size_t i = first; i < before.time.size(); ++i)
    for (std::size_t j = 0; j < first; ++j)
      if (std::abs(before.time[j] - (before.time[i] - at + 60.0 / 30.0 + 4.0)) < 1e-3) worst = std::max(worst, norm(before.estimate[i] - before.estimate[j])), ++compared;
  for (std::size_t j = 0; j < first; ++j) spread = std::max(spread, norm(before.estimate[j] - before.estimate[0]));
  std::printf("       전에 낸 자세와 최대 %.1f %% 차이 (지나온 폭의), %d 장\n", 100.0 * worst / spread, compared);
  CHECK(compared > 30);
  CHECK(worst < 0.05 * spread);
}

SRF_TEST(visual_odometry_says_so_when_it_starts_over) {
  VisualOdometry vo({});
  prepare(vo);
  const Path path = stroll();
  run(vo, path, 0.0, 5.0);
  run(vo, path, 5.0, 7.0, [](double) { return true; });
  CHECK_EQ(1, vo.stats().lost);
  CHECK_EQ(1, vo.stats().restarts);
  CHECK(!vo.scale_known());
  run(vo, path, 7.0, 11.0);
  CHECK(vo.state() == VisualOdometry::State::tracking);
}

SRF_TEST(visual_odometry_refuses_an_imu_without_gravity) {
  VisualOdometry::Options options;
  options.imu_fusion = true;
  VisualOdometry vo(options);
  prepare(vo);
  for (int i = 0; i < 120; ++i) vo.add_imu(i * 0.01, {0, 0, 0}, {0.05, 0.0, 0.1});
  CHECK(vo.stats().gravity_missing);
  const auto image = picture(stroll(), 1.0);
  CHECK(!vo.add_image(1.1, image.data(), kWidth, kHeight, kWidth));
}

// ── 노드 ──
namespace {

namespace msgs = srf_engine::msgs;

struct NodeWorld {
  std::shared_ptr<srf_engine::SimulatedTimeSource> clock = std::make_shared<srf_engine::SimulatedTimeSource>();
  std::unique_ptr<srf_engine::Context> context;
  std::unique_ptr<srf_engine::Node> world;
  msgs::DiagnosticStatus status;
  int odometry = 0, clouds = 0, transforms = 0;
  msgs::Odometry last;

  NodeWorld() {
    srf_engine::Context::Options options;
    options.time_source = clock, options.executor_threads = 0;
    context = std::make_unique<srf_engine::Context>(options);
    world = std::make_unique<srf_engine::Node>(*context, "world");
    auto& topics = context->topics();
    topics.subscribe<msgs::Odometry>("odom", [this](const msgs::Odometry& m) { ++odometry, last = m; });
    topics.subscribe<msgs::PointCloud2>("points", [this](const msgs::PointCloud2&) { ++clouds; }, srf_engine::QOS_SENSOR_DATA);
    topics.subscribe<msgs::TFMessage>(srf_tf::TF_TOPIC_NAME, [this](const msgs::TFMessage&) { ++transforms; }, srf_engine::QOS_TF);
    topics.subscribe<msgs::DiagnosticArray>("diagnostics", [this](const msgs::DiagnosticArray& m) {
      for (const auto& s : m.status)
        if (s.name == "visual odometry") status = s;
    });
  }
  static msgs::TransformStamped fixed(const char* child, const Pose& p) {
    const V3 w = log_so3(p.r);
    const double angle = norm(w), k = angle < 1e-9 ? 0.5 : std::sin(0.5 * angle) / angle;
    msgs::TransformStamped m;
    m.header.frame_id = "base_link", m.child_frame_id = child;
    m.transform = {{p.p[0], p.p[1], p.p[2]}, {k * w[0], k * w[1], k * w[2], std::cos(0.5 * angle)}};
    return m;
  }
  void mounts() { world->publish(srf_tf::TF_STATIC_TOPIC_NAME, msgs::TFMessage{{fixed("camera", camera_mount()), fixed("imu", imu_mount())}}, srf_engine::QOS_TF_STATIC); }
  void lens(double at, double focal = kFocal) {
    msgs::CameraInfo c;
    c.header = {at, "camera"}, c.width = kWidth, c.height = kHeight, c.distortion_model = "plumb_bob", c.d.assign(5, 0.0);
    c.k = {focal, 0, 0.5 * kWidth, 0, focal, 0.5 * kHeight, 0, 0, 1};
    world->publish("camera/color/camera_info", c, srf_engine::QOS_SENSOR_DATA);
  }
  void image(const Path& path, double at) {
    const auto gray = picture(path, at);
    msgs::Image m;
    m.header = {at, "camera"}, m.width = kWidth, m.height = kHeight, m.encoding = "rgb8", m.step = 3 * kWidth;
    m.data.reserve(gray.size() * 3);
    for (const auto g : gray) m.data.insert(m.data.end(), {g, g, g});
    world->publish("camera/color/image_raw", std::move(m), srf_engine::QOS_SENSOR_DATA);
  }
  void play(const Path& path, double from, double to, bool with_lens = true) {
    for (int i = static_cast<int>(std::lround(from * 30.0)); i < static_cast<int>(std::lround(to * 30.0)); ++i) {
      clock->set(i / 30.0);
      if (with_lens) lens(i / 30.0);
      image(path, i / 30.0);
    }
  }
};

}  // namespace

SRF_TEST(visual_odometry_node_publishes_and_marks_the_unknown_scale) {
  NodeWorld w;
  VisualOdometryNode node(*w.context);
  w.play(stroll(), 0.0, 0.3, false);  // camera_info 없이
  w.clock->set(1.1);
  CHECK_EQ(0, w.odometry);
  CHECK(w.status.level == 1 && w.status.message.find("렌즈 값이 없다") != std::string::npos);
  w.lens(1.2, 0.0);  // 보정값 없는 camera_info (k = 0)
  w.clock->set(2.2);
  CHECK(w.status.level == 2 && w.status.message.find("보정값이 없다") != std::string::npos);
  w.play(stroll(), 2.2, 2.4);  // tf_static 없이
  CHECK_EQ(0, w.odometry);
  w.mounts();
  w.play(stroll(), 2.4, 6.0);
  CHECK(w.odometry > 40);
  CHECK(w.transforms > 40);
  CHECK(w.clouds >= 2);
  CHECK(w.last.header.frame_id == "odom" && w.last.child_frame_id == "base_link");
  CHECK(w.last.pose.covariance[0] == VisualOdometryNode::kUnknownScaleVariance);  // 미터라고 하지 않는다
  CHECK(w.last.pose.covariance[35] < 1.0);
  CHECK(w.status.level == 1 && w.status.message.find("크기 모름") != std::string::npos);
  w.clock->set(10.0);
  CHECK(w.status.message.find("영상이 없다") != std::string::npos);
}

SRF_TEST(visual_odometry_node_topics_switch_off_and_the_work_stops) {
  NodeWorld w;
  VisualOdometryNode node(*w.context);
  w.mounts();
  w.play(stroll(), 0.0, 3.0);
  CHECK(w.odometry > 10 && w.clouds > 0);
  node.set_parameter("enable_points", false);
  const int clouds = w.clouds, before = w.odometry;
  w.play(stroll(), 3.0, 3.5);
  CHECK_EQ(clouds, w.clouds);
  CHECK(w.odometry > before);  // odom 은 그대로
  node.set_parameter("enable_odom", false);
  node.set_parameter("publish_tf", false);
  const auto frames = node.frames();
  const int odometry = w.odometry, transforms = w.transforms;
  w.play(stroll(), 3.5, 4.5);
  CHECK_EQ(odometry, w.odometry);
  CHECK_EQ(transforms, w.transforms);
  CHECK(node.frames() == frames);  // 낼 것이 없으면 영상을 풀지도 않는다
  w.clock->set(5.6);
  CHECK(w.status.level == 0 && w.status.message.find("꺼져") != std::string::npos);
  node.set_parameter("enable_odom", true);
  w.play(stroll(), 5.6, 9.0);
  CHECK(w.odometry > odometry + 30);
}

SRF_TEST(visual_odometry_node_starts_over_when_time_goes_back_and_drops_a_broken_image) {
  NodeWorld w;
  VisualOdometryNode node(*w.context);
  w.mounts();
  w.play(stroll(), 0.0, 3.0);
  const int before = w.odometry;
  CHECK(before > 10);
  msgs::Image broken;
  broken.header = {3.0, "camera"}, broken.width = kWidth, broken.height = kHeight, broken.encoding = "jpeg", broken.data = {0xFF, 0xD8, 0xFF, 0xDB, 0x00};
  w.world->publish("camera/color/image_raw", broken, srf_engine::QOS_SENSOR_DATA);  // 죽지 않고 버린다
  // 녹화를 처음부터 다시 튼다 (메시지의 시각만 뒤로 간다)
  for (int i = 0; i < 90; ++i) {
    w.clock->set(3.1 + i / 30.0);
    w.lens(i / 30.0), w.image(stroll(), i / 30.0);
  }
  CHECK(w.odometry > before + 10);
}

SRF_TEST(visual_odometry_node_with_imu_waits_for_the_scale) {
  NodeWorld w;
  VisualOdometryNode node(*w.context, "visual_odometry", {{"enable_imu_fusion", true}});
  w.mounts();
  w.play(stroll(), 0.0, 1.0);
  w.clock->set(1.05);
  CHECK_EQ(0, w.odometry);
  CHECK(w.status.message.find("IMU 가 없다") != std::string::npos);
  const Path imu = carried(stroll());
  double metric_from = -1.0;
  for (int i = 220; i < 2000; ++i) {  // 200 Hz, 영상은 30 Hz
    const double at = i / 200.0;
    w.clock->set(at);
    const auto s = imu.imu(at);
    msgs::Imu m;
    m.header = {at, "imu"};
    m.angular_velocity = {s.gyro[0], s.gyro[1], s.gyro[2]}, m.linear_acceleration = {s.accel[0], s.accel[1], s.accel[2]};
    w.world->publish("imu/data", m, srf_engine::QOS_SENSOR_DATA);
    if (static_cast<int>(at * 30.0) != static_cast<int>((i - 1) / 200.0 * 30.0)) {
      const int before = w.odometry;
      w.lens(at), w.image(stroll(), at);
      CHECK(w.odometry == before || node.odometry().scale_known());  // 크기를 알기 전에는 내지 않는다
      if (w.odometry > 0 && metric_from < 0.0) metric_from = at;
    }
  }
  std::printf("       %.1f s 부터 미터\n", metric_from);
  CHECK(w.odometry > 30);
  CHECK(w.last.pose.covariance[0] < 1.0);
  CHECK(w.status.level == 0 && w.status.message.find("미터") != std::string::npos);
}
