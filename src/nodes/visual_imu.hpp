#pragma once

// IMU 사전적분 (Forster et al., "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", T-RO 2017).
// 두 장 사이의 자이로 · 가속도를 앞 장의 몸 좌표에서 한 번만 쌓아 두고, bias 가 조금 바뀌면 1 차로 고친다.
#include <algorithm>
#include <array>
#include <deque>
#include <vector>

#include "visual_math.hpp"

namespace srf_localization::visual {

struct ImuSample {
  double time = 0.0;
  V3 gyro{};   // rad/s
  V3 accel{};  // m/s², 중력이 든 값 (가만히 있으면 위로 9.81)
};

struct ImuNoise {  // 연속 시간 밀도
  double gyro = 0.000244;        // rad/s/√Hz
  double gyro_walk = 0.000019393;  // rad/s²/√Hz
  double accel = 0.001862;       // m/s²/√Hz
  double accel_walk = 0.003;     // m/s³/√Hz
};

using M9 = std::array<double, 81>;

class Preintegration {
 public:
  Preintegration() = default;
  Preintegration(const V3& gyro_bias, const V3& accel_bias) : bg(gyro_bias), ba(accel_bias) {}

  // 두 표본 사이를 가운데 값으로 (중점 적분). dt 는 0 보다 커야 한다
  void add(const V3& gyro0, const V3& accel0, const V3& gyro1, const V3& accel1, double step, const ImuNoise& noise) {
    steps_.push_back({gyro0, accel0, gyro1, accel1, step});
    integrate(steps_.back(), noise);
  }
  void repropagate(const V3& gyro_bias, const V3& accel_bias, const ImuNoise& noise) {
    auto steps = std::move(steps_);
    const bool gap = broken;
    *this = Preintegration(gyro_bias, accel_bias);
    broken = gap;
    for (const auto& s : steps) integrate(s, noise);
    steps_ = std::move(steps);
  }

  struct Delta {
    M3 r;
    V3 v, p;
  };
  // bias 가 (bg, ba) 에서 조금 옮긴 때의 값
  [[nodiscard]] Delta corrected(const V3& gyro_bias, const V3& accel_bias) const {
    const V3 dg = gyro_bias - bg, da = accel_bias - ba;
    return {r * exp_so3(r_bg * dg), v + v_bg * dg + v_ba * da, p + p_bg * dg + p_ba * da};
  }

  V3 bg{}, ba{};
  double dt = 0.0;
  M3 r = kIdentity;
  V3 v{}, p{};
  M3 r_bg{}, v_bg{}, v_ba{}, p_bg{}, p_ba{};  // 바뀐 bias 에 대한 야코비안
  M9 covariance{};                            // [p, θ, v]
  bool broken = false;                        // 이 사이에 IMU 가 끊겼다: 항으로 쓰지 않는다

 private:
  struct Step {
    V3 gyro0, accel0, gyro1, accel1;
    double dt;
  };

  void integrate(const Step& s, const ImuNoise& noise) {
    const V3 w = 0.5 * (s.gyro0 + s.gyro1) - bg;
    const M3 turn = exp_so3(s.dt * w), jr = right_jacobian(s.dt * w), next = r * turn;
    const V3 a0 = s.accel0 - ba, a1 = s.accel1 - ba;
    const V3 accel = 0.5 * (r * a0 + next * a1);  // 앞 장의 몸 좌표
    const double h = s.dt, h2 = 0.5 * h * h;
    // 가속도가 방향 · bias 를 따라 바뀌는 만큼. 방향의 변화는 한 걸음 (10 ms 안) 이라 앞 자세의 것으로 본다
    const M3 mean = 0.5 * (r + next), lever = -1.0 * (r * hat(0.5 * (a0 + a1)));

    // 공분산: x' = F x + G n,  x = [p, θ, v]
    M9 f{};
    const auto put = [](M9& m, int i, int j, const M3& b) {
      for (int a = 0; a < 3; ++a)
        for (int c = 0; c < 3; ++c) m[(i + a) * 9 + j + c] = b[a * 3 + c];
    };
    put(f, 0, 0, kIdentity), put(f, 0, 3, h2 * lever), put(f, 0, 6, h * kIdentity);
    put(f, 3, 3, t(turn));
    put(f, 6, 3, h * lever), put(f, 6, 6, kIdentity);
    M9 fc{}, next_covariance{};
    for (int i = 0; i < 9; ++i)
      for (int k = 0; k < 9; ++k)
        if (f[i * 9 + k] != 0.0)
          for (int j = 0; j < 9; ++j) fc[i * 9 + j] += f[i * 9 + k] * covariance[k * 9 + j];
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 9; ++j)
        for (int k = 0; k < 9; ++k) next_covariance[i * 9 + j] += fc[i * 9 + k] * f[j * 9 + k];
    const double qa = noise.accel * noise.accel / h, qg = noise.gyro * noise.gyro / h;  // 이산 잡음의 분산
    const M3 jj = (h * h * qg) * (jr * t(jr));
    for (int i = 0; i < 3; ++i) {
      next_covariance[i * 9 + i] += h2 * h2 * qa;
      next_covariance[i * 9 + i + 6] += h2 * h * qa, next_covariance[(i + 6) * 9 + i] += h2 * h * qa;
      next_covariance[(i + 6) * 9 + i + 6] += h * h * qa;
      for (int j = 0; j < 3; ++j) next_covariance[(3 + i) * 9 + 3 + j] += jj[i * 3 + j];
    }
    covariance = next_covariance;

    p_ba = p_ba + h * v_ba + (-h2) * mean;
    p_bg = p_bg + h * v_bg + h2 * (lever * r_bg);
    v_ba = v_ba + (-h) * mean;
    v_bg = v_bg + h * (lever * r_bg);
    r_bg = t(turn) * r_bg + (-h) * jr;
    p = p + h * v + h2 * accel;
    v = v + h * accel;
    r = orthonormal(next);
    dt += h;
  }

  std::vector<Step> steps_;
};

inline constexpr double kImuGap = 0.05;  // s: 표본 사이가 이보다 벌어지면 끊긴 것

// 시각이 늘어나는 표본들의 from – to 를 사전적분에 더한다. 표본이 없거나 벌어졌으면 pre 를 broken 으로 하고 false
inline bool integrate(const std::deque<ImuSample>& imu, Preintegration& pre, double from, double to, const ImuNoise& noise) {
  if (!(to > from)) return true;
  auto next = std::upper_bound(imu.begin(), imu.end(), from, [](double t, const ImuSample& s) { return t < s.time; });
  if (next == imu.begin() || imu.empty() || imu.back().time < to) {
    pre.broken = true;
    return false;
  }
  const auto between = [](const ImuSample& a, const ImuSample& b, double time) {
    const double u = (time - a.time) / (b.time - a.time);
    return ImuSample{time, a.gyro + u * (b.gyro - a.gyro), a.accel + u * (b.accel - a.accel)};
  };
  auto before = next - 1;
  double at = from;
  ImuSample now = next == imu.end() ? *before : between(*before, *next, from);
  while (at < to) {
    if (next == imu.end() || next->time - before->time > kImuGap) {
      pre.broken = true;
      return false;
    }
    const ImuSample end = next->time <= to ? *next : between(*before, *next, to);
    if (end.time - at > 1e-6) pre.add(now.gyro, now.accel, end.gyro, end.accel, end.time - at, noise);
    now = end, at = end.time;
    before = next, ++next;
  }
  return true;
}

}  // namespace srf_localization::visual
