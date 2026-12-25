#include "srf_localization/nodes/icp_odometry_node.hpp"

#include "icp_odometry_opencl.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization/nodes/diff_drive_odometry_node.hpp"
#include "visual_imu.hpp"

namespace srf_localization {

using namespace srf_engine;



namespace {

using V3 = std::array<double, 3>;
using M3 = std::array<double, 9>;
using Pose = IcpOdometry::Pose;

// 적응 문턱 (KISS-ICP AdaptiveThreshold) 을 실내 깊이 카메라 (수 m) 크기로 줄인 값
constexpr double kInitialSigma = 0.3;  // 모델 오차 표본이 없을 때 (m)
constexpr double kMinMotion = 0.01;    // 이보다 작은 모델 오차는 표본으로 안 센다 (m)
constexpr int kMinCorrespondences = 30;  // 가까운 벽만 보이면 7.5 cm 복셀로 백 개 남짓뿐이다 — 그래도 맞춘다
constexpr double kPictureShare = 1.0;   // photometric: 밝기 항의 크기를 ICP 의 이만큼까지 (0.1 은 맨벽 기울기를 못 잡고, 10 은 자리를 끌고 간다)
constexpr double kPictureNoise = 0.02;  // 밝기 (0 – 1) 의 σ
constexpr double kPictureEdge = 0.005;  // 한 칸에 이만큼 밝기가 바뀌는 점만 (결 있는 점)
constexpr std::size_t kPictureLeast = 50, kPictureMost = 3000;  // 열쇠 장의 점 수
constexpr double kKeyMove = 0.15, kKeyTurn = 8.0 * 3.14159265358979323846 / 180.0;  // 이만큼 움직이면 열쇠 장을 바꾼다 (m, rad)
constexpr double kFaceTilt = 8.0 * 3.14159265358979323846 / 180.0;  // level_to_planes: 이 안으로 수평 · 수직인 면만 바닥 · 천장 · 벽으로 본다
constexpr double kFacePatch = 0.25, kFaceRange = 5.0, kFaceShare = 0.08;  // 면 조각 (m), 이보다 먼 점은 안 쓴다 (m), 보이는 점의 이만큼은 한 면이어야 한다
constexpr double kPrior = 1e-3;  // 예측 쪽으로 당기는 세기 (정규방정식 대각 평균에 대한 비)
constexpr int kMinNormalPoints = 6;
constexpr double kSigmaFloor = 0.003;  // 가까운 점도 이만큼은 흔들린다고 본다 (m) — 가중이 끝없이 커지지 않게
constexpr double kVariance = 1e-3;         // odom 공분산 대각 (맞추기 성공)
constexpr double kLostVariance = 1.0;
constexpr double kLostDecay = 0.5;  // 실패한 장마다 속도에 곱한다
// solution_remapping: 잡음을 뺀 정보와 등속 예측 섞기
constexpr double kNoiseMargin = 2.0;  // 헤시안에서 예상 잡음의 이 배를 뺀다 (깊이 잡음은 이웃끼리 뭉쳐 식보다 크다: 맨벽 방향의 정보 / 잡음은 1.1 – 2.6)
constexpr double kAcceleration = 2.0;         // 손에 든 몸의 가속 (m/s²): 등속 예측이 한 장에 이만큼 (× dt²) 어긋난다
constexpr double kAngularAcceleration = 5.0;  // 돌기 (rad/s²)
// imu_fusion: 자이로 · 이동의 필터. 교실 · 사무실 시뮬 7 판에서 골랐다 (채점은 따로 둔 2 판)
constexpr double kPointSigma = 0.03;  // ICP 의 정보 = JᵀWJ / 이것² (m): 점들의 잡음은 뭉쳐 있어 한 점의 잡음보다 크게 본다
constexpr double kImuNoiseMargin = 1.0;  // 이때는 헤시안에서 예상 잡음만큼만 뺀다: 남은 약한 정보도 이동의 필터가 여러 장에 걸쳐 쓴다
constexpr double kMountStart = 3.0 * 3.14159265358979323846 / 180.0, kLateStart = 0.01;  // 처음 σ (rad/s, rad, s)
constexpr double kBiasKnown = 0.006;  // bias 의 σ 가 이 안이어야 회전을 자이로에 맡긴다 (rad/s): 두어 초 가만히 들면 된다
constexpr double kGyroScale = 0.003;  // 자이로 눈금의 오차 (돈 양에 대한 비)
constexpr double kIcpTurnSigma = 0.007, kIcpTurnClump = 3.0;  // 가만히 있을 때 ICP 방향의 흔들림: 가장 작은 σ (rad), 잰 분산에 곱하는 값 (장끼리 뭉친다)
constexpr double kIcpTurnWalk = 0.008, kIcpTurnGain = 0.02;   // 움직일 때 ICP 방향이 밀리는 양 (rad/√s), 돈 양에 대한 비
constexpr double kHandSpeed = 0.8, kHandWalk = 0.5;  // 손에 든 카메라의 속도의 σ (m/s), 속도가 바뀌는 양 (m/s/√s)
constexpr double kPlainSigma = 0.005;  // prior 없이 푼 ICP 의 자리의 σ (m)
constexpr double kBlindSigma = 0.05;   // 자리의 σ 가 이보다 크면 안 보이는 방향이 있다고 알린다 (m)
constexpr double kImuPatience = 0.3;   // IMU 가 이만큼 (s) 안 오면 기다리지 않는다
constexpr std::size_t kWaitForImu = 5;  // 이만큼 밀리면 IMU 없이 푼다 (장)
// zero_velocity_update: 이 시간 (s) 의 표본이 모두 평균에서 이만큼 안이면 멈춘 것 (rad/s, m/s²).
// 책상에 세운 아이폰 11 Pro Max 는 자이로 0.017 · 가속도 0.15 까지 (2026-12-25, 20 초), 손에 들면 떨림만으로 넘는다
constexpr double kRestTime = 0.5, kRestGyro = 0.03, kRestAccel = 0.25;
constexpr double kStillTurn = 0.15, kStillSpeed = 0.1, kStillTime = 0.3;  // 이 시간 (s) 고른 속도가 이보다 느리면 가만히 든 것 (rad/s, m/s). 손 떨림은 들어도 된다
constexpr double kDegenerateRatio = 1e-3;  // 헤시안 고유값이 가장 큰 것의 이 배 미만이면 안 보이는 방향

V3 mul(const M3& r, const V3& v) {
  return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}
M3 mul(const M3& a, const M3& b) {
  M3 c{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) c[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
  return c;
}
M3 transpose(const M3& r) { return {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]}; }
V3 cross(const V3& a, const V3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// n 에 수직인 단위 벡터 하나
V3 tangent(const V3& n) {
  const V3 t = std::abs(n[2]) < 0.9 ? V3{n[1], -n[0], 0.0} : V3{0.0, n[2], -n[1]};
  const double length = std::sqrt(dot(t, t));
  return {t[0] / length, t[1] / length, t[2] / length};
}

// 회전 벡터 → 회전 (Rodrigues)
M3 exp_so3(const V3& w) {
  const double theta = std::sqrt(dot(w, w));
  const M3 k{0, -w[2], w[1], w[2], 0, -w[0], -w[1], w[0], 0};
  const double a = theta < 1e-12 ? 1.0 : std::sin(theta) / theta;
  const double b = theta < 1e-12 ? 0.5 : (1.0 - std::cos(theta)) / (theta * theta);
  const M3 kk = mul(k, k);
  M3 r{1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (int i = 0; i < 9; ++i) r[i] += a * k[i] + b * kk[i];
  return r;
}
V3 log_so3(const M3& r) {
  const double theta = std::acos(std::clamp((r[0] + r[4] + r[8] - 1.0) / 2.0, -1.0, 1.0));
  const double scale = theta < 1e-9 ? 0.5 : theta / (2.0 * std::sin(theta));
  return {scale * (r[7] - r[5]), scale * (r[2] - r[6]), scale * (r[3] - r[1])};
}

Pose compose(const Pose& a, const Pose& b) {
  Pose c;
  c.rotation = mul(a.rotation, b.rotation);
  const V3 t = mul(a.rotation, b.translation);
  c.translation = {t[0] + a.translation[0], t[1] + a.translation[1], t[2] + a.translation[2]};
  return c;
}
Pose inverse(const Pose& a) {
  Pose c;
  c.rotation = transpose(a.rotation);
  const V3 t = mul(c.rotation, a.translation);
  c.translation = {-t[0], -t[1], -t[2]};
  return c;
}

msgs::Quaternion to_quaternion(const M3& r) {
  msgs::Quaternion q;
  const double trace = r[0] + r[4] + r[8];
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q = {(r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s, s / 4.0};
  } else if (r[0] > r[4] && r[0] > r[8]) {
    const double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
    q = {s / 4.0, (r[1] + r[3]) / s, (r[2] + r[6]) / s, (r[7] - r[5]) / s};
  } else if (r[4] > r[8]) {
    const double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
    q = {(r[1] + r[3]) / s, s / 4.0, (r[5] + r[7]) / s, (r[2] - r[6]) / s};
  } else {
    const double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
    q = {(r[2] + r[6]) / s, (r[5] + r[7]) / s, s / 4.0, (r[3] - r[1]) / s};
  }
  return math::normalize(q);
}
M3 to_rotation(const msgs::Quaternion& q) {
  M3 r{};
  for (int col = 0; col < 3; ++col) {
    const auto c = math::rotate(q, msgs::Vector3{col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    r[col] = c.x, r[3 + col] = c.y, r[6 + col] = c.z;
  }
  return r;
}

// 3x3 대칭 행렬의 가장 작은 고유값의 고유벡터 (Jacobi 회전)
// 대칭 6x6 고유분해 (Jacobi 회전). vectors 의 열 k 가 values[k] 의 고유벡터
void jacobi_eigen6(std::array<double, 36> a, std::array<double, 6>& values, std::array<double, 36>& vectors) {
  vectors.fill(0.0);
  for (int i = 0; i < 6; ++i) vectors[i * 7] = 1.0;
  for (int sweep = 0; sweep < 50; ++sweep) {
    double off = 0.0;
    for (int p = 0; p < 6; ++p)
      for (int q = p + 1; q < 6; ++q) off += a[p * 6 + q] * a[p * 6 + q];
    if (off < 1e-30) break;
    for (int p = 0; p < 6; ++p)
      for (int q = p + 1; q < 6; ++q) {
        if (std::abs(a[p * 6 + q]) < 1e-300) continue;
        const double theta = (a[q * 6 + q] - a[p * 6 + p]) / (2.0 * a[p * 6 + q]);
        const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double cs = 1.0 / std::sqrt(t * t + 1.0), sn = t * cs;
        for (int k = 0; k < 6; ++k) {  // A ← Jᵀ A J
          const double akp = a[k * 6 + p], akq = a[k * 6 + q];
          a[k * 6 + p] = cs * akp - sn * akq, a[k * 6 + q] = sn * akp + cs * akq;
        }
        for (int k = 0; k < 6; ++k) {
          const double apk = a[p * 6 + k], aqk = a[q * 6 + k];
          a[p * 6 + k] = cs * apk - sn * aqk, a[q * 6 + k] = sn * apk + cs * aqk;
        }
        for (int k = 0; k < 6; ++k) {
          const double vkp = vectors[k * 6 + p], vkq = vectors[k * 6 + q];
          vectors[k * 6 + p] = cs * vkp - sn * vkq, vectors[k * 6 + q] = sn * vkp + cs * vkq;
        }
      }
  }
  for (int i = 0; i < 6; ++i) values[i] = a[i * 7];
}

V3 smallest_eigenvector(M3 a) {
  M3 v{1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (int sweep = 0; sweep < 8; ++sweep) {
    for (const auto& [p, q] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}}) {
      const double apq = a[p * 3 + q];
      if (std::abs(apq) < 1e-18) continue;
      const double theta = (a[q * 3 + q] - a[p * 3 + p]) / (2.0 * apq);
      const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
      const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
      for (int k = 0; k < 3; ++k) {
        const double kp = a[k * 3 + p], kq = a[k * 3 + q];
        a[k * 3 + p] = c * kp - s * kq, a[k * 3 + q] = s * kp + c * kq;
      }
      for (int k = 0; k < 3; ++k) {
        const double pk = a[p * 3 + k], qk = a[q * 3 + k];
        a[p * 3 + k] = c * pk - s * qk, a[q * 3 + k] = s * pk + c * qk;
      }
      for (int k = 0; k < 3; ++k) {
        const double kp = v[k * 3 + p], kq = v[k * 3 + q];
        v[k * 3 + p] = c * kp - s * kq, v[k * 3 + q] = s * kp + c * kq;
      }
    }
  }
  int i = 0;
  if (a[4] < a[i * 4]) i = 1;
  if (a[8] < a[i * 4]) i = 2;
  return {v[i], v[3 + i], v[6 + i]};
}

// 6x6 대칭 양의 정부호 풀기 (Cholesky). 못 풀면 false
// 대칭 양의 정부호 N×N (Cholesky)
template <int N>
bool solve(std::array<double, N * N> a, std::array<double, N> b, std::array<double, N>& x) {
  for (int j = 0; j < N; ++j) {
    double d = a[j * N + j];
    for (int k = 0; k < j; ++k) d -= a[j * N + k] * a[j * N + k];
    if (!(d > 0.0)) return false;
    a[j * N + j] = std::sqrt(d);
    for (int i = j + 1; i < N; ++i) {
      double s = a[i * N + j];
      for (int k = 0; k < j; ++k) s -= a[i * N + k] * a[j * N + k];
      a[i * N + j] = s / a[j * N + j];
    }
  }
  for (int i = 0; i < N; ++i) {
    for (int k = 0; k < i; ++k) b[i] -= a[i * N + k] * b[k];
    b[i] /= a[i * N + i];
  }
  for (int i = N - 1; i >= 0; --i) {
    for (int k = i + 1; k < N; ++k) b[i] -= a[k * N + i] * b[k];
    b[i] /= a[i * N + i];
  }
  x = b;
  return true;
}
bool solve6(const std::array<double, 36>& a, const std::array<double, 6>& b, std::array<double, 6>& x) { return solve<6>(a, b, x); }

// 늘 떠 있는 일꾼들: run(job) 은 job(0..size-1) 을 한 번씩 돌리고 다 끝나면 돌아온다 (0 은 부른 스레드)
class WorkerPool {
 public:
  explicit WorkerPool(unsigned size) : size_(std::max(1U, size)) {
    for (unsigned i = 1; i < size_; ++i) workers_.emplace_back([this, i] { loop(i); });
  }
  ~WorkerPool() {
    {
      std::lock_guard lock(mutex_);
      stop_ = true;
      ++generation_;
    }
    wake_.notify_all();
    for (auto& worker : workers_) worker.join();
  }
  [[nodiscard]] unsigned size() const { return size_; }
  void run(const std::function<void(unsigned)>& job) {
    if (size_ == 1) return job(0);
    {
      std::lock_guard lock(mutex_);
      job_ = &job;
      pending_ = size_ - 1;
      ++generation_;
    }
    wake_.notify_all();
    job(0);
    std::unique_lock lock(mutex_);
    done_.wait(lock, [this] { return pending_ == 0; });
  }

 private:
  void loop(unsigned index) {
    std::uint64_t seen = 0;
    for (;;) {
      const std::function<void(unsigned)>* job = nullptr;
      {
        std::unique_lock lock(mutex_);
        wake_.wait(lock, [&] { return generation_ != seen; });
        seen = generation_;
        if (stop_) return;
        job = job_;
      }
      (*job)(index);
      std::lock_guard lock(mutex_);
      if (--pending_ == 0) done_.notify_one();
    }
  }

  unsigned size_;
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::condition_variable done_;
  const std::function<void(unsigned)>* job_ = nullptr;
  unsigned pending_ = 0;
  std::uint64_t generation_ = 0;
  bool stop_ = false;
};

// [0, n) 을 일꾼 수만큼 나눈 c 번째 구간
std::pair<std::size_t, std::size_t> chunk(std::size_t n, unsigned c, unsigned chunks) {
  return {n * c / chunks, n * (c + 1) / chunks};
}

std::uint64_t voxel_key(std::int64_t x, std::int64_t y, std::int64_t z) {
  constexpr std::uint64_t kMask = (1ULL << 21) - 1;
  return ((static_cast<std::uint64_t>(x) & kMask) << 42) | ((static_cast<std::uint64_t>(y) & kMask) << 21) | (static_cast<std::uint64_t>(z) & kMask);
}
std::array<std::int64_t, 3> voxel_of(const V3& p, double inverse_size) {
  return {static_cast<std::int64_t>(std::floor(p[0] * inverse_size)), static_cast<std::int64_t>(std::floor(p[1] * inverse_size)),
          static_cast<std::int64_t>(std::floor(p[2] * inverse_size))};
}

// 복셀마다 점들의 평균 하나: 깊이 잡음 (멀수록 z² 로 커진다) 을 줄인다 — 처음 점 하나만 쓰면 잡음이 그대로 남아 앞뒤 움직임을 못 잰다
// shade · out_shade: 점마다 밝기 (0 – 1, NaN = 색 없는 점) 도 색 있는 점끼리 같이 평균낸다 (없으면 nullptr)
std::vector<V3> downsample(const std::vector<V3>& points, double size, const std::vector<float>* shade = nullptr, std::vector<float>* out_shade = nullptr) {
  std::unordered_map<std::uint64_t, std::size_t> slot;
  slot.reserve(points.size());
  std::vector<V3> sum;
  std::vector<int> count, lit;  // lit: 색이 있는 점 수
  if (out_shade != nullptr) out_shade->clear();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const V3& p = points[i];
    const auto v = voxel_of(p, 1.0 / size);
    const auto [it, fresh] = slot.try_emplace(voxel_key(v[0], v[1], v[2]), sum.size());
    if (out_shade != nullptr) {
      if (fresh) out_shade->push_back(0.0F), lit.push_back(0);
      if (std::isfinite((*shade)[i])) (*out_shade)[it->second] += (*shade)[i], ++lit[it->second];
    }
    if (fresh) {
      sum.push_back(p);
      count.push_back(1);
    } else {
      V3& s = sum[it->second];
      s[0] += p[0], s[1] += p[1], s[2] += p[2];
      ++count[it->second];
    }
  }
  for (std::size_t i = 0; i < sum.size(); ++i)
    for (double& x : sum[i]) x /= count[i];
  if (out_shade != nullptr)
    for (std::size_t i = 0; i < sum.size(); ++i) (*out_shade)[i] /= static_cast<float>(lit[i]);  // 하나도 없으면 0/0 = NaN
  return sum;
}

// 시각이 있는 점 (연속 시간): 칸마다 처음 점 하나 (시각을 평균내지 않는다 — 한 바퀴 이음매에서 0 과 끝이 섞이면 엉뚱한 시각이 된다)
void downsample_timed(const std::vector<V3>& points, const std::vector<double>& times, double size, std::vector<V3>& out, std::vector<double>& out_times) {
  std::unordered_set<std::uint64_t> seen;
  seen.reserve(points.size());
  out.clear(), out_times.clear();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto v = voxel_of(points[i], 1.0 / size);
    if (!seen.insert(voxel_key(v[0], v[1], v[2])).second) continue;
    out.push_back(points[i]);
    out_times.push_back(times[i]);
  }
}

// 깊이 잡음 줄이기 (센서 좌표): 시선 방향을 angle (rad) 칸으로 나눠 칸마다 거리 중앙값 근처 (3σ) 점들의 평균 하나로.
// 깊이 카메라의 잡음은 시선을 따라서만 크게 (z²) 흔들린다 — 3D 복셀로 평균내면 시선을 따라 번진 점이 여러 칸에 나뉘어 표면이 두꺼워지고
// 법선이 시선 쪽으로 기울어 (앞뒤 움직임이 높이로 샌다) 앞으로 간 만큼을 덜 잰다. 같은 시선끼리 먼저 평균내면 잡음만 준다.
// 거리 자르기 (min_range · max_range) 는 평균낸 뒤에 한다: 먼저 자르면 경계 근처 칸은 잡음이 안쪽으로 쏠린 점만 남아
// 카메라를 따라다니는 껍질이 생기고, ICP 가 그 껍질에 맞춰 "안 움직였다" 쪽으로 끌린다
std::vector<V3> filter_depth(const std::vector<std::array<float, 3>>& points, const IcpOdometry::Options& options, WorkerPool& pool, const std::vector<float>* shade = nullptr,
                             std::vector<float>* out_shade = nullptr) {
  const double min2 = options.min_range * options.min_range, max2 = options.max_range * options.max_range;
  std::vector<V3> out;
  if (options.depth_filter_angle <= 0.0) {
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto& p = points[i];
      const double d2 = static_cast<double>(p[0]) * p[0] + static_cast<double>(p[1]) * p[1] + static_cast<double>(p[2]) * p[2];
      if (!std::isfinite(d2) || d2 < min2 || d2 > max2) continue;
      out.push_back({p[0], p[1], p[2]});
      if (out_shade != nullptr) out_shade->push_back((*shade)[i]);
    }
    return out;
  }
  // 1) 점마다 시선 칸 (단위 구 위의 격자) · 거리
  const double inverse_angle = 1.0 / options.depth_filter_angle;
  std::vector<std::uint64_t> keys(points.size());
  std::vector<double> range(points.size());
  pool.run([&](unsigned c) {
    const auto [begin, end] = chunk(points.size(), c, pool.size());
    for (std::size_t i = begin; i < end; ++i) {
      const auto& p = points[i];
      const double d2 = static_cast<double>(p[0]) * p[0] + static_cast<double>(p[1]) * p[1] + static_cast<double>(p[2]) * p[2];
      keys[i] = detail::kEmptyKey;
      if (!std::isfinite(d2) || d2 < 1e-12) continue;
      range[i] = std::sqrt(d2);
      const auto v = voxel_of(V3{p[0] / range[i], p[1] / range[i], p[2] / range[i]}, inverse_angle);
      keys[i] = voxel_key(v[0], v[1], v[2]);
    }
  });
  // 2) 같은 칸끼리 모은다 (칸마다 점 번호가 이어지게). 이웃 픽셀은 거의 같은 칸이라 앞의 답을 먼저 본다
  std::unordered_map<std::uint64_t, std::uint32_t> slot;
  slot.reserve(points.size() / 4);
  std::vector<std::uint32_t> bin(points.size()), start;
  std::uint64_t last_key = detail::kEmptyKey;
  std::uint32_t last = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (keys[i] == detail::kEmptyKey) continue;
    if (keys[i] != last_key) {
      const auto [it, fresh] = slot.try_emplace(keys[i], static_cast<std::uint32_t>(start.size()));
      if (fresh) start.push_back(0);
      last_key = keys[i], last = it->second;
    }
    bin[i] = last;
    ++start[last];
  }
  std::uint32_t total = 0;
  for (std::uint32_t& s : start) total += std::exchange(s, total);
  std::vector<std::uint32_t> next = start, members(total);
  for (std::size_t i = 0; i < points.size(); ++i)
    if (keys[i] != detail::kEmptyKey) members[next[bin[i]]++] = static_cast<std::uint32_t>(i);
  std::vector<std::uint32_t> order;  // 칸을 내는 차례
  order.reserve(slot.size());
  for (const auto& [key, b] : slot) order.push_back(b);
  // 3) 칸마다 평균
  std::vector<V3> means(order.size());
  std::vector<float> lights(order.size());
  std::vector<std::uint8_t> kept(order.size());
  pool.run([&](unsigned c) {
    const auto [begin, end] = chunk(order.size(), c, pool.size());
    std::vector<double> ranges;
    for (std::size_t k = begin; k < end; ++k) {
      const std::uint32_t *from = members.data() + start[order[k]], *to = members.data() + next[order[k]];
      ranges.clear();
      for (const std::uint32_t* i = from; i != to; ++i) ranges.push_back(range[*i]);
      std::nth_element(ranges.begin(), ranges.begin() + static_cast<std::ptrdiff_t>(ranges.size() / 2), ranges.end());
      const double median = ranges[ranges.size() / 2];
      const double tolerance = 3.0 * std::max(kSigmaFloor, options.depth_noise * median * median);  // 경계 너머 (다른 물체) 는 빼고
      V3 sum{};
      float light = 0.0F;
      int count = 0, lit = 0;
      for (const std::uint32_t* i = from; i != to; ++i) {
        if (std::abs(range[*i] - median) > tolerance) continue;
        if (shade != nullptr && std::isfinite((*shade)[*i])) light += (*shade)[*i], ++lit;
        sum[0] += points[*i][0], sum[1] += points[*i][1], sum[2] += points[*i][2];
        ++count;
      }
      means[k] = {sum[0] / count, sum[1] / count, sum[2] / count};
      lights[k] = light / static_cast<float>(lit);
      const double m2 = dot(means[k], means[k]);
      kept[k] = m2 >= min2 && m2 <= max2;
    }
  });
  out.reserve(order.size());
  for (std::size_t k = 0; k < order.size(); ++k) {
    if (kept[k] == 0) continue;
    out.push_back(means[k]);
    if (out_shade != nullptr) out_shade->push_back(lights[k]);
  }
  return out;
}

// 점마다 이번 장에서 잰 면: 법선 (둘레 점의 주성분, 납작하지 않으면 NaN) 과, 깊이가 갈라지는 가장자리인지.
// 가장자리 = 둘레 점이 한쪽에만 있고, 빈 쪽의 시선에 거리가 다른 점이 있다. 그쪽에 아무것도 안 보이면 (화각 끝 · 깊이 구멍) 가장자리로 치지 않는다
struct Surroundings {
  std::vector<V3> normals;
  std::vector<char> edge;
};
Surroundings surroundings(const std::vector<V3>& frame, const std::vector<V3>& source, const V3& origin, double voxel_size, WorkerPool& pool) {
  constexpr double kNear = 0.2, kRay = 0.04;  // 칸: 둘레 (m), 시선 (rad)
  constexpr double kOneSided = 0.3;           // 반원의 무게중심은 반지름의 0.42 만큼 치우친다
  constexpr double kFlat = 0.05;              // 두께² / 전체 흩어짐
  std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells, rays;
  std::vector<double> range(frame.size());
  const auto key_at = [](const std::array<std::int64_t, 3>& v, int x, int y, int z) { return voxel_key(v[0] + x, v[1] + y, v[2] + z); };
  for (std::size_t i = 0; i < frame.size(); ++i) {
    const V3 d{frame[i][0] - origin[0], frame[i][1] - origin[1], frame[i][2] - origin[2]};
    range[i] = std::max(1e-6, std::sqrt(dot(d, d)));
    cells[key_at(voxel_of(frame[i], 1.0 / kNear), 0, 0, 0)].push_back(static_cast<std::uint32_t>(i));
    rays[key_at(voxel_of(V3{d[0] / range[i], d[1] / range[i], d[2] / range[i]}, 1.0 / kRay), 0, 0, 0)].push_back(static_cast<std::uint32_t>(i));
  }
  const auto around = [&](const auto& table, const std::array<std::int64_t, 3>& v, const auto& visit) {
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        for (int z = -1; z <= 1; ++z)
          if (const auto it = table.find(key_at(v, x, y, z)); it != table.end())
            for (const std::uint32_t i : it->second) visit(i);
  };
  Surroundings out;
  constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
  out.normals.assign(source.size(), {kUnknown, kUnknown, kUnknown}), out.edge.assign(source.size(), 0);
  pool.run([&](unsigned c) {
    const auto [begin, end] = chunk(source.size(), c, pool.size());
    for (std::size_t k = begin; k < end; ++k) {
      const V3& p = source[k];
      const V3 ray{p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]};
      const double far = std::sqrt(dot(ray, ray)), radius = std::clamp(0.05 * far, 2.5 * voxel_size, kNear);
      V3 mean{};
      M3 spread{};
      int count = 0;
      around(cells, voxel_of(p, 1.0 / kNear), [&](std::uint32_t i) {
        const V3 d{frame[i][0] - p[0], frame[i][1] - p[1], frame[i][2] - p[2]};
        if (dot(d, d) > radius * radius) return;
        ++count;
        for (int a = 0; a < 3; ++a) {
          mean[a] += d[a];
          for (int b = 0; b < 3; ++b) spread[a * 3 + b] += d[a] * d[b];
        }
      });
      if (count < kMinNormalPoints) continue;
      for (double& m : mean) m /= count;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) spread[a * 3 + b] = spread[a * 3 + b] / count - mean[a] * mean[b];
      const V3 n = smallest_eigenvector(spread), thick = mul(spread, n);
      if (!(dot(n, thick) < kFlat * (spread[0] + spread[4] + spread[8]))) continue;  // 모서리 · 잡음: 법선을 모른다
      out.normals[k] = n;
      const double lift = dot(n, mean);
      const V3 lean{mean[0] - lift * n[0], mean[1] - lift * n[1], mean[2] - lift * n[2]};
      const double length = std::sqrt(dot(lean, lean));
      if (length < kOneSided * radius) continue;
      const V3 beyond{ray[0] - 0.7 * radius * lean[0] / length, ray[1] - 0.7 * radius * lean[1] / length, ray[2] - 0.7 * radius * lean[2] / length};  // 빈 쪽 (센서에서 본)
      const double reach = std::max(1e-6, std::sqrt(dot(beyond, beyond)));
      const V3 toward{beyond[0] / reach, beyond[1] / reach, beyond[2] / reach};
      around(rays, voxel_of(toward, 1.0 / kRay), [&](std::uint32_t i) {
        const V3 u{(frame[i][0] - origin[0]) / range[i] - toward[0], (frame[i][1] - origin[1]) / range[i] - toward[1], (frame[i][2] - origin[2]) / range[i] - toward[2]};
        if (dot(u, u) < 0.25 * kRay * kRay && std::abs(range[i] - reach) > radius) out.edge[k] = 1;
      });
    }
  });
  return out;
}

// LeGO-LOAM (Shan & Englot 2018) 바닥 나누기를 깊이 카메라에: 점 (base 좌표) 을 중력 (up_from_base) 으로 세워 방위 · 고도 angle 칸의
// 격자 (= 라이다의 열 · 링) 에 놓고, 같은 열에서 고도가 이웃한 두 점을 잇는 선의 기울기 atan2(Δz, √(Δx² + Δy²)) 가 kGroundAngle 안이면
// 둘 다 바닥. 라이다처럼 수평선 아래 (센서보다 낮은 점) 만 본다. 반환: 점마다 바닥이면 true
std::vector<bool> segment_ground(const std::vector<V3>& points, const M3& up_from_base, const V3& sensor, double angle) {
  constexpr double kGroundAngle = 10.0 * 3.14159265358979323846 / 180.0;  // LeGO-LOAM 문턱 (센서 기울기는 up_from_base 가 이미 뺐다)
  std::vector<bool> ground(points.size(), false);
  if (angle <= 0.0) return ground;
  const V3 o = mul(up_from_base, sensor);
  std::unordered_map<std::int64_t, std::vector<std::pair<std::int64_t, std::size_t>>> columns;  // 방위 칸 → (고도 칸, 점)
  std::vector<V3> up(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const V3 q = mul(up_from_base, points[i]);
    up[i] = {q[0] - o[0], q[1] - o[1], q[2] - o[2]};
    if (up[i][2] >= 0.0) continue;  // 수평선 위
    const double azimuth = std::atan2(up[i][1], up[i][0]), elevation = std::atan2(up[i][2], std::hypot(up[i][0], up[i][1]));
    columns[static_cast<std::int64_t>(std::floor(azimuth / angle))].emplace_back(static_cast<std::int64_t>(std::floor(elevation / angle)), i);
  }
  for (auto& [column, cells] : columns) {
    std::sort(cells.begin(), cells.end());
    for (std::size_t k = 0; k + 1 < cells.size(); ++k) {
      if (cells[k + 1].first - cells[k].first != 1) continue;  // 이웃 링이 아니다
      const V3& a = up[cells[k].second];
      const V3& b = up[cells[k + 1].second];
      const double slope = std::atan2(b[2] - a[2], std::hypot(b[0] - a[0], b[1] - a[1]));
      if (std::abs(slope) <= kGroundAngle) ground[cells[k].second] = ground[cells[k + 1].second] = true;
    }
  }
  return ground;
}

// 지도 칸: 점 (odom 좌표) 과 그 점의 깊이 잡음 σ (본 거리로 정한다), 칸마다 법선 하나 (27 이웃의 σ 가중 PCA)
struct MapPoint {
  std::array<float, 3> point;
  float sigma = 0.0F;
  float shade = std::numeric_limits<float>::quiet_NaN();  // 밝기 (0 – 1), 색이 없으면 NaN
};
struct Voxel {
  std::vector<MapPoint> points;
  std::array<float, 3> normal{};
  float planarity = 1.0F;  // λ3 / (λ1 + λ2 + λ3): 0 = 평면, 1/3 = 덩어리 (GenZ-ICP)
  float normal_variance = 0.0F;  // 법선 기울기 분산 (rad²): 면에서 벗어난 분산 / (점 수 × 면 안 퍼짐)
  std::array<float, 3> middle{};  // 밝기 = light + gradient·(p − middle) (이웃에 맞춘 평면)
  float light = 0.0F;
  std::array<float, 3> gradient{};  // 면 위 밝기 기울기 (1/m, Park 2017 의 d_p). 색이 없으면 0
  float gradient_variance = 0.0F;
  bool has_normal = false;
};
// 칸은 unordered_map 이 갖고 (주소가 그대로다 — GPU 거울 · 짝이 가리킨다), 찾기는 옆의 납작한 표 (열린 주소) 로: 한 장에 수십만 번 찾는다
class VoxelMap {
 public:
  using Cells = std::unordered_map<std::uint64_t, Voxel>;
  [[nodiscard]] const Voxel* at(std::uint64_t key) const {  // 없으면 nullptr
    if (keys_.empty()) return nullptr;
    const std::size_t mask = keys_.size() - 1;
    for (std::size_t h = detail::flat_hash(key, bits_); keys_[h] != detail::kEmptyKey; h = (h + 1) & mask)
      if (keys_[h] == key) return cells_[h];
    return nullptr;
  }
  Voxel& operator[](std::uint64_t key) {
    const auto [it, fresh] = map_.try_emplace(key);
    if (fresh) {
      if (2 * map_.size() > keys_.size()) grow();
      else put(key, &it->second);
    }
    return it->second;
  }
  void erase(std::uint64_t key) {
    const std::size_t mask = keys_.size() - 1;
    std::size_t hole = detail::flat_hash(key, bits_);
    while (keys_[hole] != key) hole = (hole + 1) & mask;
    for (std::size_t h = (hole + 1) & mask; keys_[h] != detail::kEmptyKey; h = (h + 1) & mask) {  // 뒤를 당겨 빈자리를 메운다
      const std::size_t home = detail::flat_hash(keys_[h], bits_);
      if (((h - home) & mask) < ((h - hole) & mask)) continue;
      keys_[hole] = keys_[h], cells_[hole] = cells_[h], hole = h;
    }
    keys_[hole] = detail::kEmptyKey;
    map_.erase(key);
  }
  // 납작한 표의 자리마다 (key, 칸): 여러 일꾼이 나눠 훑는다. 빈자리는 nullptr
  [[nodiscard]] std::size_t slots() const { return keys_.size(); }
  [[nodiscard]] std::pair<std::uint64_t, const Voxel*> slot(std::size_t h) const { return {keys_[h], keys_[h] == detail::kEmptyKey ? nullptr : cells_[h]}; }
  [[nodiscard]] Cells::const_iterator begin() const { return map_.begin(); }
  [[nodiscard]] Cells::const_iterator end() const { return map_.end(); }

 private:
  void put(std::uint64_t key, const Voxel* cell) {
    const std::size_t mask = keys_.size() - 1;
    std::size_t h = detail::flat_hash(key, bits_);
    while (keys_[h] != detail::kEmptyKey) h = (h + 1) & mask;
    keys_[h] = key, cells_[h] = cell;
  }
  void grow() {
    bits_ = keys_.empty() ? 12 : bits_ + 1;
    keys_.assign(std::size_t{1} << bits_, detail::kEmptyKey), cells_.assign(keys_.size(), nullptr);
    for (const auto& [key, voxel] : map_) put(key, &voxel);
  }
  Cells map_;
  std::vector<std::uint64_t> keys_;
  std::vector<const Voxel*> cells_;
  int bits_ = 0;
};
constexpr std::size_t kPointsPerVoxel = 20;
// level_to_floor: 바닥 찾기 (find_floor) 와 세우기
constexpr double kFloorCheckPeriod = 0.1;  // s
constexpr double kFloorRange = 4.0;        // 이보다 먼 점은 거칠어 안 쓴다 (m)
constexpr double kFloorMinHeight = 0.9, kFloorMaxHeight = 2.2;  // 센서에서 바닥까지 (m): 0.9 아래는 책상 면 (0.72 m) 을 선 자세로 내려다본 것이다
constexpr double kFloorShare = 0.1;        // 보이는 점의 이만큼은 바닥이어야 한다
constexpr double kFloorBelow = 0.02;       // 바닥 아래로 이만큼 넘게 보이면 바닥이 아니다 (책상 면 · 단)
constexpr double kFloorSpread = 0.25;      // 바닥 점이 퍼진 폭 (좁은 쪽 표준 편차, m) — 좁은 띠는 기울기를 못 정한다
constexpr double kFloorNormal = 0.94;      // cos 20°: 그 점의 지도 면이 바닥과 나란하다
constexpr std::size_t kFloorAgree = 6;     // 연달아 이만큼 같은 답이어야 세운다
constexpr double kFloorSameTilt = 2.0 * 3.14159265358979323846 / 180.0, kFloorSameHeight = 0.05;  // 같은 답
constexpr double kFloorTrackTilt = 8.0 * 3.14159265358979323846 / 180.0, kFloorTrackHeight = 0.15;  // 세운 뒤: 이 안이면 한 장만 보고도 밀림으로 본다
constexpr double kFloorOther = 0.5;  // 이보다 높이가 다르면 다른 바닥이다 (m)
constexpr double kFloorOtherTilt = 45.0 * 3.14159265358979323846 / 180.0;  // 아는 위쪽 (시작 자세, 세운 뒤는 odom) 에서 이보다 기운 면은 바닥이 아니다: 숙이고 시작한 카메라가 고개를 들면 앞의 벽이 바닥 꼴이다
constexpr double kFloorTimeConstant = 2.0;  // 세운 뒤 밀림을 고치는 빠르기 (s)
constexpr double kSweepDistance = 0.5;  // 이만큼 (m) 움직일 때마다 local_map_radius 밖의 칸을 버린다
constexpr double kCoarseScale = 4.0;  // 굵은 지도 복셀 = voxel_size × 이것
constexpr std::array<bool, 6> kAllDof{true, true, true, true, true, true};
constexpr std::array<bool, 6> kGroundDof{false, false, true, true, true, false};  // LeGO-LOAM 1 단계: z · roll · pitch
constexpr std::array<bool, 6> kPlanarDof{true, true, false, false, false, true};  // 2 단계: x · y · yaw
constexpr double kGroundGrid = 0.02;  // depth_filter_angle 이 0 일 때 바닥 격자 칸 (rad)
constexpr double kGroundNormal = 0.9848;  // cos 10°: 지도 바닥 면 (법선이 위)
constexpr int kMinGround = 100;  // 바닥 짝이 이보다 적으면 (벽에 붙어 바닥이 띠만 보인다) 기울기가 안 정해진다 → 1 단계 건너뜀
constexpr double kCtLocation = 0.001;  // CT-ICP beta_location_consistency 기본값
constexpr double kCtVelocity = 0.001;  // CT-ICP beta_constant_velocity 기본값
constexpr double kCtOrientation = 0.001;  // CT-ICP beta_orientation_consistency (손에 든 Newer College 설정값 — 기본값은 0)
constexpr double kFlatGate = 0.15;  // flat_floor: 바닥에서 이만큼 (m) 넘게 뜬 수평면은 바닥이 아니다
constexpr double kPlanarityThreshold = 0.1;  // GenZ-ICP 기본값: λ3/Σλ 가 이보다 작으면 평면 짝 (점대면)
constexpr int kYawSteps = 6;          // 제자리 yaw 시험: ±kYawSteps × kYawStep
constexpr double kYawStep = 4.0 * 3.14159265358979323846 / 180.0;
constexpr double kYawMargin = 1.1;    // 예측보다 이만큼 (비) 더 잘 맞아야 옮긴다

// 짝 찾기 설정: gate (m) 보다 먼 짝은 버린다, kernel 은 Geman-McClure 크기, reach 는 이웃 복셀 범위.
// 깊이 잡음은 센서에서 멀수록 depth_noise·z² 로 커지고 시선 방향으로만 흔들린다 → 그 잡음이 법선에 비친 만큼 가중을 낮춘다
struct Match {
  double gate = 0.0;
  double kernel = 0.0;
  int reach = 1;
  double depth_noise = 0.0;
  V3 origin{};  // 센서 자리 (base 좌표)
  bool adaptive = false;  // GenZ-ICP: 평면이 아닌 짝은 점대점으로 따로 쌓는다
  double floor_height = std::numeric_limits<double>::quiet_NaN();  // 수치면 바닥 단계가 지도 대신 odom 의 평평한 바닥 z = 이것에 맞춘다
  bool plain = false;     // Kinematic-ICP: 가중 없는 몫도 쌓는다
  bool noise = false;     // 헤시안에 든 잡음도 모은다 (solution_remapping)
  const std::vector<float>* shade = nullptr;  // 점마다 밝기: 색 짝도 쌓는다 (Park 2017)
  std::size_t geometry = std::numeric_limits<std::size_t>::max();  // 앞에서 이만큼만 점대면 짝도 (그 뒤는 색만 — 바닥 점)
  double color_noise = 0.0;  // 밝기 σ (0 – 1)
  bool ground = false;    // LeGO-LOAM 1 단계: 바닥 점은 법선이 위를 보는 지도 칸 (바닥 면) 에만 점대면으로
  const std::vector<V3>* normals = nullptr;  // 점마다 이번 장에서 잰 법선 (base 좌표, 모르면 NaN)
  double least_facing = 0.0;                 // 두 법선의 |cos| 가 이보다 작은 짝은 버린다
};

struct Accumulator {
  std::array<double, 36> noise{};  // 헤시안에 든 잡음의 기댓값 (Hatleskog & Alexis 2024 식 15)
  // 색 짝: 카메라 노출이 장마다 달라 밝기 전체가 옮겨 간 만큼 (b) 을 같이 푼다 — b 의 행 (jb) · 대각 (bb) · 우변 (br)
  std::array<double, 6> jb{};
  double bb = 0.0, br = 0.0;
  std::array<double, 36> jtj{};
  std::array<double, 6> jtr{};
  double residual2 = 0.0;
  int count = 0;
  // GenZ-ICP: 평면 아닌 짝의 점대점 몫 (adaptive 일 때만). 섞기 α = 평면 짝 / 전체
  std::array<double, 36> point_jtj{};
  std::array<double, 6> point_jtr{};
  int point_count = 0;
  // Kinematic-ICP (바퀴 모드): 가중 없는 JᵀJ · Jᵀr 와 가장 가까운 점까지 거리² 합 (β = 1 / 평균 거리²)
  std::array<double, 36> plain_jtj{};
  std::array<double, 6> plain_jtr{};
  double nearest2 = 0.0;
};

// 짝 찾기 + 정규방정식 쌓기: source[begin, end) 를 pose 로 옮겨 이웃 복셀의 가장 가까운 지도 점에 맞춘다 (점대면, 그 칸의 법선).
// 잔차 r = n·(p − q), 야코비안 [n, p × n] (왼쪽 곱 갱신 T ← exp(δ)·T). GPU 백엔드는 이 함수 하나를 바꾼다
// GPU 가 찾은 짝 (점 i → 칸 안 점 번호 · 칸 자리, GpuMirror 순서). 없으면 (nullptr) cpu 가 이웃 칸을 뒤진다
struct Found {
  const std::int32_t* matches = nullptr;  // 점마다 (칸 안 점 번호, 칸 자리)
  const double* points = nullptr;         // 점마다 odom 좌표 (x, y, z, 0) — 짝 찾기에 쓴 그 값 (연속 시간은 다시 보간하지 않는다)
  const std::vector<const Voxel*>* voxels = nullptr;
};

// 면 (법선 n) 안쪽으로 고르게 흔들리는 단위 방향의 잡음 (분산 × 가중 = scale) 이 JᵀWJ 에 넣는 기댓값
void add_noise(std::array<double, 36>& noise, const V3& n, const V3& arm, double scale) {
  const V3 e1 = tangent(n);
  for (const V3& e : {e1, cross(n, e1)}) {
    const V3 t = cross(arm, e);
    const std::array<double, 6> c{e[0], e[1], e[2], t[0], t[1], t[2]};
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b) noise[a * 6 + b] += scale * c[a] * c[b];
  }
}

// 이웃 복셀 (±reach) 에서 가장 가까운 지도 점. best: gate² 로 불러 거리² 로 돌려받는다. 없으면 nullptr.
// 가까운 칸부터 보고, 칸 상자까지의 거리가 이미 찾은 것보다 멀면 건너뛴다 — 27 · 125 칸 대부분을 안 연다
struct Nearest {
  const MapPoint* point = nullptr;
  const Voxel* voxel = nullptr;
};
template <int Reach>
constexpr auto kNeighbors = [] {
  constexpr int side = 2 * Reach + 1;
  std::array<std::array<int, 3>, static_cast<std::size_t>(side * side * side)> cells{};
  std::size_t n = 0;
  for (int far = 0; far <= 3 * Reach * Reach; ++far)
    for (int x = -Reach; x <= Reach; ++x)
      for (int y = -Reach; y <= Reach; ++y)
        for (int z = -Reach; z <= Reach; ++z)
          if (x * x + y * y + z * z == far) cells[n++] = {x, y, z};
  return cells;
}();
template <int Reach>
Nearest nearest(const VoxelMap& map, double voxel_size, const V3& p, bool ground, double& best) {
  constexpr double kSlack = 1e-4;  // 지도 점은 float 라 제 칸 밖으로 이만큼은 못 나간다 (m)
  Nearest out;
  const auto v = voxel_of(p, 1.0 / voxel_size);
  std::array<std::array<double, 2 * Reach + 1>, 3> gap{};  // 축마다 그 칸 상자까지의 거리²
  for (std::size_t a = 0; a < 3; ++a)
    for (int d = -Reach; d <= Reach; ++d) {
      const double g = d == 0 ? 0.0 : d > 0 ? static_cast<double>(v[a] + d) * voxel_size - p[a] : p[a] - static_cast<double>(v[a] + d + 1) * voxel_size;
      const double clear = std::max(0.0, g - kSlack);
      gap[a][static_cast<std::size_t>(d + Reach)] = clear * clear;
    }
  for (const auto& d : kNeighbors<Reach>) {
    if (gap[0][static_cast<std::size_t>(d[0] + Reach)] + gap[1][static_cast<std::size_t>(d[1] + Reach)] + gap[2][static_cast<std::size_t>(d[2] + Reach)] >= best) continue;
    const Voxel* cell = map.at(voxel_key(v[0] + d[0], v[1] + d[1], v[2] + d[2]));
    if (cell == nullptr || !cell->has_normal) continue;
    if (ground && std::abs(cell->normal[2]) < kGroundNormal) continue;
    for (const MapPoint& m : cell->points) {
      const double ex = p[0] - m.point[0], ey = p[1] - m.point[1], ez = p[2] - m.point[2];
      const double d2 = ex * ex + ey * ey + ez * ez;
      if (d2 < best) best = d2, out = {&m, cell};
    }
  }
  return out;
}

Accumulator accumulate(const VoxelMap& map, double voxel_size, const std::vector<V3>& source, const Pose& pose, std::size_t begin,
                       std::size_t end, const Match& match, const Found* gpu = nullptr) {
  Accumulator out;
  const double k2 = match.kernel * match.kernel;
  const V3 origin = mul(pose.rotation, match.origin);
  for (std::size_t i = begin; i < end; ++i) {
    const V3 rotated = mul(pose.rotation, source[i]);
    const V3 p{rotated[0] + pose.translation[0], rotated[1] + pose.translation[1], rotated[2] + pose.translation[2]};
    if (match.ground && std::isfinite(match.floor_height)) {  // 평평한 바닥: r = z − h, n = (0, 0, 1)
      const double r = p[2] - match.floor_height;
      if (std::abs(r) > std::min(match.gate, kFlatGate)) continue;  // 책상 · 선반 윗면 (평평하지만 바닥 아님) 은 빼고
      const V3 ray{rotated[0] - origin[0], rotated[1] - origin[1], rotated[2] - origin[2]};
      const double z2 = dot(ray, ray);
      const double source_sigma = match.depth_noise * z2;
      const double K2 = k2 + source_sigma * source_sigma * ray[2] * ray[2] / std::max(z2, 1e-12);
      const double w = (K2 / (K2 + r * r)) * (K2 / (K2 + r * r)) * (k2 / K2);
      const std::array<double, 6> jacobian{0, 0, 1, p[1] - pose.translation[1], -(p[0] - pose.translation[0]), 0};
      for (int a = 0; a < 6; ++a) {
        out.jtr[a] += w * jacobian[a] * r;
        for (int b = a; b < 6; ++b) out.jtj[a * 6 + b] += w * jacobian[a] * jacobian[b];
      }
      out.residual2 += r * r;
      ++out.count;
      continue;
    }
    double best = match.gate * match.gate;
    const MapPoint* found = nullptr;
    const Voxel* found_voxel = nullptr;
    if (gpu != nullptr && gpu->matches[2 * i] != -2) {  // -2: GPU 가 float 로 못 갈랐다 → 아래 cpu 찾기
      if (const std::int32_t k = gpu->matches[2 * i]; k >= 0) {
        found_voxel = (*gpu->voxels)[static_cast<std::size_t>(gpu->matches[2 * i + 1])], found = &found_voxel->points[static_cast<std::size_t>(k)];
        const double ex = p[0] - found->point[0], ey = p[1] - found->point[1], ez = p[2] - found->point[2];
        best = ex * ex + ey * ey + ez * ez;
      }
    } else {
      const Nearest hit = match.reach == 1 ? nearest<1>(map, voxel_size, p, match.ground, best) : nearest<2>(map, voxel_size, p, match.ground, best);
      found = hit.point, found_voxel = hit.voxel;
    }
    if (found == nullptr) continue;
    if (match.normals != nullptr && found_voxel->planarity < kPlanarityThreshold) {  // 모서리 칸의 법선은 두 면이 섞인 것이라 못 견준다
      const V3 mine = mul(pose.rotation, (*match.normals)[i]);
      if (std::abs(mine[0] * found_voxel->normal[0] + mine[1] * found_voxel->normal[1] + mine[2] * found_voxel->normal[2]) < match.least_facing) continue;  // NaN 이면 남긴다
    }
    const V3 arm{p[0] - pose.translation[0], p[1] - pose.translation[1], p[2] - pose.translation[2]};
    if (match.shade != nullptr && !match.ground) {
      // Colored ICP (Park et al. 2017): 밝기 차 C(q) + d·(p − q) − C(p) 를 기울기 크기로 나눠 m 로 — 기울기 방향으로 선 점대면 짝과 같다.
      // 밝기 잡음 σ 는 color_noise/|d| m. 3σ 넘는 기울기만: 무늬 없는 벽의 잡음 기울기는 방향이 아무렇게나다
      const V3 d{found_voxel->gradient[0], found_voxel->gradient[1], found_voxel->gradient[2]};
      const double steep2 = dot(d, d), shade = (*match.shade)[i];
      if (steep2 > 9.0 * found_voxel->gradient_variance && std::isfinite(shade)) {
        const double steep = std::sqrt(steep2);
        const V3 u{d[0] / steep, d[1] / steep, d[2] / steep};
        const auto& m = found_voxel->middle;
        const double r = (found_voxel->light - shade) / steep + u[0] * (p[0] - m[0]) + u[1] * (p[1] - m[1]) + u[2] * (p[2] - m[2]);
        const double K2 = k2 + match.color_noise * match.color_noise / steep2;
        const double w = (K2 / (K2 + r * r)) * (K2 / (K2 + r * r)) * (k2 / K2);
        const V3 pu = cross(arm, u);
        const std::array<double, 6> j{u[0], u[1], u[2], pu[0], pu[1], pu[2]};
        for (int a = 0; a < 6; ++a) {
          out.jtr[a] += w * j[a] * r, out.jb[a] += w * j[a] / steep;
          for (int b = a; b < 6; ++b) out.jtj[a * 6 + b] += w * j[a] * j[b];
        }
        out.bb += w / steep2, out.br += w * r / steep;
        if (match.noise) add_noise(out.noise, {found_voxel->normal[0], found_voxel->normal[1], found_voxel->normal[2]}, arm, w * found_voxel->gradient_variance / steep2);
      }
      if (i >= match.geometry) continue;
    }
    if (match.adaptive && !match.ground && found_voxel->planarity >= kPlanarityThreshold) {
      // 점대점: r = p − q (3), J = [I, −[p − c]×]. 잡음은 시선 방향 전부 + 지도 점
      const V3 e{p[0] - found->point[0], p[1] - found->point[1], p[2] - found->point[2]};
      const V3 ray{rotated[0] - origin[0], rotated[1] - origin[1], rotated[2] - origin[2]};
      const double source_sigma = match.depth_noise * dot(ray, ray);
      const double K2 = k2 + source_sigma * source_sigma + static_cast<double>(found->sigma) * found->sigma;
      const double r2 = dot(e, e);
      const double w = (K2 / (K2 + r2)) * (K2 / (K2 + r2)) * (k2 / K2);
      const std::array<std::array<double, 6>, 3> rows{{{1, 0, 0, 0, arm[2], -arm[1]}, {0, 1, 0, -arm[2], 0, arm[0]}, {0, 0, 1, arm[1], -arm[0], 0}}};
      for (int axis = 0; axis < 3; ++axis)
        for (int a = 0; a < 6; ++a) {
          out.point_jtr[a] += w * rows[axis][a] * e[axis];
          for (int b = a; b < 6; ++b) out.point_jtj[a * 6 + b] += w * rows[axis][a] * rows[axis][b];
        }
      ++out.point_count;  // 잔차² (σ 판정 · 공분산) 은 점대면 짝만
      continue;
    }
    const V3 n{found_voxel->normal[0], found_voxel->normal[1], found_voxel->normal[2]};
    const double r = n[0] * (p[0] - found->point[0]) + n[1] * (p[1] - found->point[1]) + n[2] * (p[2] - found->point[2]);
    const V3 ray{rotated[0] - origin[0], rotated[1] - origin[1], rotated[2] - origin[2]};
    const double z2 = dot(ray, ray), along = dot(n, ray);
    const double source_sigma = match.depth_noise * z2;  // 시선 방향 σ = depth_noise·z²
    const double s2 = source_sigma * source_sigma * along * along / std::max(z2, 1e-12) + static_cast<double>(found->sigma) * found->sigma;
    const double K2 = k2 + s2;  // 잡음만큼 커널을 넓히고 그만큼 가중을 낮춘다 (역분산)
    const double w = (K2 / (K2 + r * r)) * (K2 / (K2 + r * r)) * (k2 / K2);  // Geman-McClure
    // 회전은 지금 자세 자리 (pose.translation) 를 중심으로: odom 원점 중심이면 멀리 갈수록 회전 = 회전 + 큰 옆걸음 이 되어
    // 둘이 엉키고 prior 가 제자리 돌기를 옆걸음으로 바꿔 버린다 (돌 때 옆으로 미끄러지던 원인)
    const V3 pn = cross(arm, n);
    const std::array<double, 6> jacobian{n[0], n[1], n[2], pn[0], pn[1], pn[2]};
    for (int a = 0; a < 6; ++a) {
      out.jtr[a] += w * jacobian[a] * r;
      for (int b = a; b < 6; ++b) out.jtj[a * 6 + b] += w * jacobian[a] * jacobian[b];
    }
    if (match.noise) {
      add_noise(out.noise, n, arm, w * found_voxel->normal_variance);
      const V3 lever = cross(ray, n);  // 점 잡음 (시선 방향 σ) 이 회전 야코비안에 넣는 몫
      const double wp = w * source_sigma * source_sigma / std::max(z2, 1e-12);
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) out.noise[(a + 3) * 6 + b + 3] += wp * lever[a] * lever[b];
    }
    if (match.plain) {
      for (int a = 0; a < 6; ++a) {
        out.plain_jtr[a] += jacobian[a] * r;
        for (int b = a; b < 6; ++b) out.plain_jtj[a * 6 + b] += jacobian[a] * jacobian[b];
      }
      out.nearest2 += best;
    }
    out.residual2 += r * r;
    ++out.count;
  }
  return out;
}

// CT-ICP (Dellenbach et al. 2022) 한 장의 시작 · 끝 자세 둘 (12 자유도) 의 정규방정식.
// 점 i 의 자세 = 시작 · 끝 사이를 시각 비율 α 로 보간 (회전 slerp, 이동 선형). 잔차 r = n·(T(α)s − q),
// 야코비안 = [(1−α)·J, α·J], J = [n, (p − t_α) × n] (자기 자리 중심 회전, 위 accumulate 와 같은 꼴)
struct CtAccumulator {
  std::array<double, 144> h{};
  std::array<double, 12> g{};
  double residual2 = 0.0;
  int count = 0;
};
Pose interpolate(const Pose& begin, const V3& turn, const Pose& end, double alpha) {  // turn = log(R_beginᵀ R_end)
  Pose p;
  p.rotation = mul(begin.rotation, exp_so3({alpha * turn[0], alpha * turn[1], alpha * turn[2]}));
  for (int a = 0; a < 3; ++a) p.translation[a] = (1.0 - alpha) * begin.translation[a] + alpha * end.translation[a];
  return p;
}
CtAccumulator accumulate_ct(const VoxelMap& map, double voxel_size, const std::vector<V3>& source, const std::vector<double>& alpha, const Pose& begin,
                            const Pose& end, std::size_t first, std::size_t last, const Match& match, const Found* gpu = nullptr) {
  CtAccumulator out;
  const double k2 = match.kernel * match.kernel;
  const V3 turn = log_so3(mul(transpose(begin.rotation), end.rotation));
  for (std::size_t i = first; i < last; ++i) {
    const double a = alpha[i];
    Pose pose;
    V3 p;
    if (gpu != nullptr) {  // 같은 식으로 이미 옮겨 둔 점 (회전 보간 exp 를 다시 안 한다)
      for (int k = 0; k < 3; ++k) pose.translation[k] = (1.0 - a) * begin.translation[k] + a * end.translation[k], p[k] = gpu->points[4 * i + k];
    } else {
      pose = interpolate(begin, turn, end, a);
      const V3 rotated = mul(pose.rotation, source[i]);
      p = {rotated[0] + pose.translation[0], rotated[1] + pose.translation[1], rotated[2] + pose.translation[2]};
    }
    double best = match.gate * match.gate;
    const MapPoint* found = nullptr;
    const Voxel* found_voxel = nullptr;
    if (gpu != nullptr && gpu->matches[2 * i] != -2) {  // -2: GPU 가 float 로 못 갈랐다 → 아래 cpu 찾기
      if (const std::int32_t k = gpu->matches[2 * i]; k >= 0) {
        found_voxel = (*gpu->voxels)[static_cast<std::size_t>(gpu->matches[2 * i + 1])], found = &found_voxel->points[static_cast<std::size_t>(k)];
        const double ex = p[0] - found->point[0], ey = p[1] - found->point[1], ez = p[2] - found->point[2];
        best = ex * ex + ey * ey + ez * ez;
      }
    } else {
      const Nearest hit = match.reach == 1 ? nearest<1>(map, voxel_size, p, false, best) : nearest<2>(map, voxel_size, p, false, best);
      found = hit.point, found_voxel = hit.voxel;
    }
    if (found == nullptr) continue;
    const V3 n{found_voxel->normal[0], found_voxel->normal[1], found_voxel->normal[2]};
    const double r = n[0] * (p[0] - found->point[0]) + n[1] * (p[1] - found->point[1]) + n[2] * (p[2] - found->point[2]);
    const double K2 = k2 + static_cast<double>(found->sigma) * found->sigma;
    const double w = (K2 / (K2 + r * r)) * (K2 / (K2 + r * r)) * (k2 / K2);  // Geman-McClure (라이다: 거리 잡음이 고르다)
    const V3 pn = cross(V3{p[0] - pose.translation[0], p[1] - pose.translation[1], p[2] - pose.translation[2]}, n);
    const std::array<double, 6> j{n[0], n[1], n[2], pn[0], pn[1], pn[2]};
    std::array<double, 12> jj{};
    for (int k = 0; k < 6; ++k) jj[k] = (1.0 - a) * j[k], jj[6 + k] = a * j[k];
    for (int x = 0; x < 12; ++x) {
      out.g[x] += w * jj[x] * r;
      for (int y = x; y < 12; ++y) out.h[x * 12 + y] += w * jj[x] * jj[y];
    }
    out.residual2 += r * r;
    ++out.count;
  }
  return out;
}

}  // namespace

#ifdef SRF_ENGINE_HAS_OPENCL
// GPU 지도의 cpu 쪽 거울: 법선 있는 칸만, 칸마다 고정 자리 (점 kPointsPerVoxel 개). 장마다 바뀐 칸만 GPU 로 흩뿌린다
struct GpuMirror {
  int bits = 0;
  std::vector<std::uint64_t> keys;   // 열린 주소 (빈 칸 kEmptyKey, 지운 칸 kErasedKey)
  std::vector<std::int32_t> slots;   // keys 자리 → 칸 자리
  std::unordered_map<std::uint64_t, std::size_t> where;  // 칸 key → keys 자리
  std::vector<const Voxel*> voxels;  // 칸 자리 → 지도 칸 (nullptr = 빈 자리). unordered_map 의 칸 주소는 rehash 에도 그대로다
  std::vector<std::int32_t> free;
  std::size_t filled = 0;            // 빈 칸이 아닌 keys 자리 (지운 칸 포함)
  std::vector<std::int32_t> hash_dirty, voxel_dirty;
  detail::MapChanges changes;
};

void mirror_remove(GpuMirror& m, std::uint64_t key) {
  const auto it = m.where.find(key);
  if (it == m.where.end()) return;
  const std::size_t h = it->second;
  const std::int32_t v = m.slots[h];
  m.keys[h] = detail::kErasedKey, m.slots[h] = -1;
  m.voxels[static_cast<std::size_t>(v)] = nullptr;
  m.free.push_back(v);
  m.hash_dirty.push_back(static_cast<std::int32_t>(h)), m.voxel_dirty.push_back(v);
  m.where.erase(it);
}

// false = 자리가 모자라다 (다시 짓는다)
bool mirror_upsert(GpuMirror& m, std::uint64_t key, const Voxel* voxel) {
  if (const auto it = m.where.find(key); it != m.where.end()) {
    m.voxel_dirty.push_back(m.slots[it->second]);
    return true;
  }
  if (m.free.empty() || 2 * (m.filled + 1) > m.keys.size()) return false;
  const std::uint64_t mask = m.keys.size() - 1;
  std::size_t h = detail::flat_hash(key, m.bits);
  while (m.keys[h] != detail::kEmptyKey && m.keys[h] != detail::kErasedKey) h = (h + 1) & mask;
  if (m.keys[h] == detail::kEmptyKey) ++m.filled;
  const std::int32_t v = m.free.back();
  m.free.pop_back();
  m.keys[h] = key, m.slots[h] = v, m.voxels[static_cast<std::size_t>(v)] = voxel, m.where[key] = h;
  m.hash_dirty.push_back(static_cast<std::int32_t>(h)), m.voxel_dirty.push_back(v);
  return true;
}

// 지도 전체로 새로 (처음 · 자리가 모자랄 때): 칸 수의 2 배 자리, 해시는 4 배
void mirror_rebuild(GpuMirror& m, const VoxelMap& map, double voxel_size, detail::IcpOpenCl& gpu, int slot) {
  std::size_t count = 0;
  for (const auto& [key, voxel] : map) count += voxel.has_normal ? 1 : 0;
  const std::size_t capacity = 2 * count + 4096;
  m.bits = 4;
  while ((std::size_t{1} << m.bits) < 2 * capacity) ++m.bits;
  m.keys.assign(std::size_t{1} << m.bits, detail::kEmptyKey);
  m.slots.assign(m.keys.size(), -1);
  m.where.clear(), m.filled = 0;
  m.voxels.assign(capacity, nullptr);
  m.free.resize(capacity);
  for (std::size_t v = 0; v < capacity; ++v) m.free[v] = static_cast<std::int32_t>(capacity - 1 - v);  // 0 번부터 쓴다
  m.hash_dirty.clear(), m.voxel_dirty.clear();
  gpu.reset_map(slot, m.bits, capacity, 1.0 / voxel_size);
  for (const auto& [key, voxel] : map)
    if (voxel.has_normal) mirror_upsert(m, key, &voxel);
}

// update_map 이 바꾼 칸 (changed) 을 거울 · GPU 에 반영
void mirror_sync(GpuMirror& m, const VoxelMap& map, double voxel_size, const std::vector<std::uint64_t>& changed, detail::IcpOpenCl& gpu, int slot) {
  bool rebuild = m.keys.empty();
  for (std::size_t i = 0; i < changed.size() && !rebuild; ++i) {
    const Voxel* cell = map.at(changed[i]);
    if (cell != nullptr && cell->has_normal) {
      rebuild = !mirror_upsert(m, changed[i], cell);
    } else {
      mirror_remove(m, changed[i]);
    }
  }
  if (rebuild) mirror_rebuild(m, map, voxel_size, gpu, slot);
  // 같은 자리가 두 번 바뀌었을 수 있다: 마지막 값만 (흩뿌리기가 겹쳐 쓰지 않게)
  for (auto* dirty : {&m.hash_dirty, &m.voxel_dirty}) {
    std::sort(dirty->begin(), dirty->end());
    dirty->erase(std::unique(dirty->begin(), dirty->end()), dirty->end());
  }
  detail::MapChanges& out = m.changes;
  out = {};
  for (const std::int32_t h : m.hash_dirty) {
    out.hash_index.push_back(h), out.hash_key.push_back(m.keys[static_cast<std::size_t>(h)]), out.hash_voxel.push_back(m.slots[static_cast<std::size_t>(h)]);
  }
  out.voxel_points.resize(m.voxel_dirty.size() * kPointsPerVoxel * 4);
  for (std::size_t i = 0; i < m.voxel_dirty.size(); ++i) {
    const std::int32_t v = m.voxel_dirty[i];
    const Voxel* voxel = m.voxels[static_cast<std::size_t>(v)];
    out.voxel_index.push_back(v);
    out.voxel_count.push_back(voxel != nullptr ? static_cast<std::int32_t>(voxel->points.size()) : 0);
    if (voxel == nullptr) {
      out.voxel_normal.insert(out.voxel_normal.end(), {0.0F, 0.0F, 0.0F, 0.0F});
      continue;
    }
    out.voxel_normal.insert(out.voxel_normal.end(), {voxel->normal[0], voxel->normal[1], voxel->normal[2], 0.0F});
    float* p = out.voxel_points.data() + i * kPointsPerVoxel * 4;
    for (const MapPoint& q : voxel->points) p[0] = q.point[0], p[1] = q.point[1], p[2] = q.point[2], p[3] = q.sigma, p += 4;
  }
  m.hash_dirty.clear(), m.voxel_dirty.clear();
  gpu.update_map(slot, out);
}
#endif

// segment_ground 가 바닥이라 한 점만
std::vector<V3> ground_of(const std::vector<V3>& points, const M3& up_from_base, const V3& sensor, const IcpOdometry::Options& options) {
  const std::vector<bool> mask = segment_ground(points, up_from_base, sensor, options.depth_filter_angle > 0.0 ? options.depth_filter_angle : kGroundGrid);
  std::vector<V3> out;
  for (std::size_t i = 0; i < points.size(); ++i)
    if (mask[i]) out.push_back(points[i]);
  return out;
}

// 연속 시간: 점마다 시각 자세 (begin · end 보간) 로 옮긴 뒤 시작 자세 기준 base 좌표로 (T_beginᵀ · T(α)) — 왜곡을 푼 점
std::vector<V3> deskew(const std::vector<V3>& frame, const std::vector<double>& times, double duration, const Pose& begin, const Pose& end) {
  const Pose to_begin = inverse(begin);
  const V3 turn = log_so3(mul(transpose(begin.rotation), end.rotation));
  std::vector<V3> out(frame.size());
  for (std::size_t i = 0; i < frame.size(); ++i) {
    const Pose at = compose(to_begin, interpolate(begin, turn, end, std::clamp(times[i] / duration, 0.0, 1.0)));
    const V3 q = mul(at.rotation, frame[i]);
    out[i] = {q[0] + at.translation[0], q[1] + at.translation[1], q[2] + at.translation[2]};
  }
  return out;
}

using V6 = std::array<double, 6>;
using M6 = std::array<double, 36>;

// 잡음을 뺀 정보와 등속 예측 섞기 (한 번의 Gauss-Newton 걸음). H = JᵀWJ, g = −JᵀWr, away = 지금 추정 − 예측, scale = 예측의 σ (√헤시안 단위).
//   1) 정보에서 잡음을 뺀다 (Hatleskog & Alexis 2024 식 15: E[Ĥ] = H + Σ): Σ 로 희게 한 공간의 고유값 (정보 / 잡음) 에서 kNoiseMargin 을 빼고
//      0 아래는 0 — 법선 잡음만으로 보이는 것 같은 방향 (맨벽을 따라가는 쪽) 은 정보가 0 이 된다. g 도 같은 비로 줄인다 (잘 보이는 방향의 해는 그대로)
//   2) 예측 (σ = scale) 과 정보로 가중해 푼다. 정보 i 인 방향의 이득 α = i/(1 + i): 0 이면 예측 그대로, 크면 ICP 그대로
// follow: 고침 (추정 − 예측) 중 속도에 넣을 몫 β/α (푼 축끼리만 쓴다). β = 2(2 − α) − 4√(1 − α) 는 등속 칼만 필터의 정상 이득 (Kalata 1984) —
//   정보가 약한 방향의 흔들리는 고침을 그대로 속도로 삼으면 (β = α) 다음 예측이 그것을 끌고 가 치우침이 장마다 커진다
bool remove_noise(const M6& hessian, const M6& noise, const V6& gradient, const std::array<bool, 6>& free, const V6& scale, double margin, M6& clean, V6& clean_g) {  // 위의 1)
  M6 h{}, l{}, white{};
  V6 g{};
  double top = 0.0;
  for (int a = 0; a < 6; ++a) top = std::max(top, free[a] ? hessian[a * 7] * scale[a] * scale[a] : 0.0);
  for (int a = 0; a < 6; ++a) {
    g[a] = free[a] ? gradient[a] * scale[a] : 0.0;
    for (int b = 0; b < 6; ++b) h[a * 6 + b] = free[a] && free[b] ? hessian[a * 6 + b] * scale[a] * scale[b] : 0.0;
  }
  for (int j = 0; j < 6; ++j) {  // Σ = L Lᵀ
    for (int i = j; i < 6; ++i) {
      double s = (free[i] && free[j] ? noise[i * 6 + j] * scale[i] * scale[j] : 0.0) + (i == j ? 1e-9 * top + 1e-12 : 0.0);
      for (int k = 0; k < j; ++k) s -= l[i * 6 + k] * l[j * 6 + k];
      if (i == j && !(s > 0.0)) return false;
      l[i * 6 + j] = i == j ? std::sqrt(s) : s / l[j * 7];
    }
  }
  const auto whiten = [&l](V6 x) {  // L⁻¹ x
    for (int i = 0; i < 6; ++i) {
      for (int k = 0; k < i; ++k) x[i] -= l[i * 6 + k] * x[k];
      x[i] /= l[i * 7];
    }
    return x;
  };
  for (int pass = 0; pass < 2; ++pass) {  // L⁻¹ H L⁻ᵀ: 열을 희게 → 뒤집기, 두 번
    const M6 from = pass == 0 ? h : white;
    for (int c = 0; c < 6; ++c) {
      V6 column{};
      for (int r = 0; r < 6; ++r) column[r] = from[r * 6 + c];
      column = whiten(column);
      for (int r = 0; r < 6; ++r) white[c * 6 + r] = column[r];
    }
  }
  V6 ratio{};  // 방향마다 정보 / 잡음
  M6 v{};
  jacobi_eigen6(white, ratio, v);
  g = whiten(g);
  clean.fill(0.0), clean_g.fill(0.0);
  for (int k = 0; k < 6; ++k) {
    const double keep = ratio[k] - margin;
    if (keep <= 0.0) continue;
    V6 q{};  // L v_k
    double along = 0.0;
    for (int a = 0; a < 6; ++a) {
      for (int b = 0; b <= a; ++b) q[a] += l[a * 6 + b] * v[b * 6 + k];
      along += v[a * 6 + k] * g[a];
    }
    for (int a = 0; a < 6; ++a) {
      clean_g[a] += keep / ratio[k] * along * q[a];
      for (int b = 0; b < 6; ++b) clean[a * 6 + b] += keep * q[a] * q[b];
    }
  }
  return true;
}
bool blend_step(const M6& hessian, const M6& noise, const V6& gradient, const V6& away, const std::array<bool, 6>& free, const V6& scale, V6& delta, M6& follow) {
  M6 clean{};
  V6 clean_g{};
  if (!remove_noise(hessian, noise, gradient, free, scale, kNoiseMargin, clean, clean_g)) return false;
  V6 info{};
  M6 u{};
  jacobi_eigen6(clean, info, u);
  M6 share{};
  delta.fill(0.0);
  for (int k = 0; k < 6; ++k) {
    const double i = std::max(0.0, info[k]), alpha = i / (1.0 + i);
    const double beta = std::min(1.0, 2.0 * (2.0 - alpha) - 4.0 * std::sqrt(1.0 - alpha));
    double along = 0.0;
    for (int a = 0; a < 6; ++a) along += u[a * 6 + k] * (clean_g[a] - away[a] / scale[a]);
    for (int a = 0; a < 6; ++a) {
      delta[a] += along / (1.0 + i) * u[a * 6 + k] * scale[a];
      for (int b = 0; b < 6; ++b) share[a * 6 + b] += (alpha > 1e-9 ? beta / alpha : 0.0) * u[a * 6 + k] * u[b * 6 + k] * scale[a] / scale[b];
    }
  }
  for (int a = 0; a < 6; ++a) {
    if (!free[a]) {
      delta[a] = 0.0;
      continue;
    }
    for (int b = 0; b < 6; ++b)
      if (free[b]) follow[a * 6 + b] = share[a * 6 + b];
  }
  return true;
}

// 자세 차 (a − b): 옮김, 자기 자리 중심 회전
V6 difference(const Pose& a, const Pose& b) {
  const V3 w = log_so3(mul(a.rotation, transpose(b.rotation)));
  return {a.translation[0] - b.translation[0], a.translation[1] - b.translation[1], a.translation[2] - b.translation[2], w[0], w[1], w[2]};
}
void move(Pose& pose, const V6& delta) {
  pose.rotation = mul(exp_so3({delta[3], delta[4], delta[5]}), pose.rotation);
  for (int a = 0; a < 3; ++a) pose.translation[a] += delta[a];
}

// 자이로가 주는 회전의 prior: 상태 [방향 오차 (지도 축, 왼쪽 곱), bias, 붙은 각도 오차 (base 축, 왼쪽 곱), 시각 차] 의 오차 칼만 필터.
// ICP 의 최소제곱에 방향의 prior 로 들어가고 (FAST-LIO, Xu & Zhang 2021), ICP 가 고친 만큼 나머지도 고친다. 붙은 각도 · 시각 차를 같이 푸는 것은 VINS-Mono (Qin 2018)
class GyroFilter {
 public:
  static constexpr int kSize = 10;
  std::deque<visual::ImuSample> samples;
  visual::ImuNoise noise;
  M3 mount{1, 0, 0, 0, 1, 0, 0, 0, 1};  // base_from_imu
  V3 bias{};
  double late = 0.0;
  bool mounted = false;
  M3 attitude{1, 0, 0, 0, 1, 0, 0, 0, 1};  // 지도에서 본 방향 (자이로로 잇고 ICP 로 고친 것)

  GyroFilter() {
    for (int a = 0; a < 3; ++a) at(a, a) = 1e-4 /* 0.6°: 지도의 첫 장 자체가 흔들려 있다 */, at(a + 6, a + 6) = kMountStart * kMountStart;
    at(9, 9) = kLateStart * kLateStart;
  }
  void start_bias(double sigma) {  // 돌기 전에 한 번: 처음 영점의 σ (rad/s)
    for (int a = 3; a < 6; ++a) at(a, a) = sigma * sigma;
  }
  // 방향을 from 에서 to 로 자이로로 잇는다. 표본이 모자라면 false (그 뒤 방향은 settle 로 준다)
  bool advance(double from, double to) {
    using namespace visual;
    const M3 map_from_base = attitude;
    Preintegration pre(bias, {});
    if (!mounted || !integrate(samples, pre, from + late, to + late, noise)) {
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < kSize; ++b) at(a, b) = at(b, a) = a == b ? 1e-4 : 0.0;
      return false;
    }
    const M3 turn = mount * pre.r * visual::t(mount);
    const V3 w0 = rate(from + late), w1 = rate(to + late);
    const M3 by_bias = map_from_base * (mount * (pre.r * pre.r_bg)), by_mount = map_from_base * (visual::kIdentity + (-1.0) * turn);
    const V3 by_late = map_from_base * (mount * (pre.r * w1 - w0));
    std::array<double, kSize * kSize> f{}, half{}, next{};
    for (int a = 0; a < kSize; ++a) f[a * kSize + a] = 1.0;
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) f[a * kSize + 3 + b] = by_bias[a * 3 + b], f[a * kSize + 6 + b] = by_mount[a * 3 + b];
      f[a * kSize + 9] = by_late[a];
    }
    for (int a = 0; a < kSize; ++a)
      for (int k = 0; k < kSize; ++k)
        if (f[a * kSize + k] != 0.0)
          for (int b = 0; b < kSize; ++b) half[a * kSize + b] += f[a * kSize + k] * p[k * kSize + b];
    for (int a = 0; a < kSize; ++a)
      for (int b = 0; b < kSize; ++b)
        for (int k = 0; k < kSize; ++k) next[a * kSize + b] += half[a * kSize + k] * f[b * kSize + k];
    p = next;
    const double dt = to - from, angle = norm(visual::log_so3(pre.r));
    for (int a = 0; a < 3; ++a) at(a, a) += noise.gyro * noise.gyro * dt + kGyroScale * kGyroScale * angle * angle, at(a + 3, a + 3) += noise.gyro_walk * noise.gyro_walk * dt;
    while (samples.size() > 2 && samples[1].time < to + late - kRestTime) samples.pop_front();
    attitude = orthonormal(map_from_base * turn);
    const V3 w = (1.0 / dt) * visual::log_so3(turn);
    const double follow = dt / (dt + kStillTime);
    slow_ = slow_ + follow * (w - slow_);
    turning = norm(slow_), fastest = norm(w), step_ = dt;
    return true;
  }
  // 이 시각까지 kRestTime 동안 IMU 가 잠잠했다 (표본이 비면 false)
  [[nodiscard]] bool resting(double stamp) const {
    using namespace visual;
    const double to = stamp + late, from = to - kRestTime;
    const auto first = std::lower_bound(samples.begin(), samples.end(), from, [](const ImuSample& s, double t) { return s.time < t; });
    const auto last = std::upper_bound(first, samples.end(), to, [](double t, const ImuSample& s) { return t < s.time; });
    const auto count = std::distance(first, last);
    if (count < 10 || first->time > from + 0.1 || std::prev(last)->time < to - 0.1) return false;
    V3 turn{}, pull{};
    for (auto s = first; s != last; ++s) turn = turn + s->gyro, pull = pull + s->accel;
    turn = (1.0 / static_cast<double>(count)) * turn, pull = (1.0 / static_cast<double>(count)) * pull;
    if (norm(turn - bias) > kRestGyro + std::max({sigma(3), sigma(4), sigma(5)}) || norm(pull) < 5.0) return false;  // 고르게 돈다 · 중력이 없다 (가속도를 안 준다)
    return std::all_of(first, last, [&](const ImuSample& s) { return norm(s.gyro - turn) < kRestGyro && norm(s.accel - pull) < kRestAccel; });
  }
  double turning = 0.0, fastest = 0.0;  // 회전 속도 (rad/s): 떨림을 고른 것, 이번 장
  // bias 를 이만큼 안다: 모르는 채로 방향을 맡기면 ICP 보다 빨리 돈다
  [[nodiscard]] bool known() const { return std::max({sigma(3), sigma(4), sigma(5)}) < kBiasKnown; }
  [[nodiscard]] M3 information() const { return inverse3(block()); }  // 방향 prior 의 정보 (rad⁻²)
  [[nodiscard]] M3 covariance() const { return block(); }
  // 자이로 없이 푼 ICP 의 방향으로 bias 를 잰다. 가만히 있으면 지도가 멈춰 있어 bias 가 보이고, 움직이면 ICP 자체가 밀려 조금만 배운다
  void measure(const M3& icp, double dt, bool still) {
    using namespace visual;
    if (!still) for (int a = 0; a < 3; ++a) at(a, a) += kIcpTurnWalk * kIcpTurnWalk * dt;
    const V3 left = visual::log_so3(icp * visual::t(attitude));
    noise_ += dt / (dt + 1.0) * (visual::dot(left, left) / 3.0 - noise_);  // ICP 의 흔들림은 장면마다 다르고 (0.1 – 0.5°) 여남은 장씩 뭉친다
    const double r = std::max(kIcpTurnSigma * kIcpTurnSigma, kIcpTurnClump * noise_);
    // 지도째 돌아갔다 (ICP 가 미끄러졌다): 방향만 따라가고 bias 는 그대로
    if (const double far = visual::dot(left, left); far > 16.0 * (at(0, 0) + at(1, 1) + at(2, 2) + 3.0 * kIcpTurnSigma * kIcpTurnSigma))
      for (int a = 0; a < 3; ++a) at(a, a) += far;
    apply(left, r * kIdentity, 0.0, -1.0);
  }
  // 방향의 prior 를 넣어 푼 ICP 의 답을 받는다. seen: ICP 가 혼자 가진 방향의 정보 (rad⁻²).
  // 지도가 이 방향으로 쌓이니 ICP 는 천천히 도는 것을 따라온다 → bias 는 곧게 걸을 때 장마다 되돌리는 양에서, ICP 의 방향이 밀리는 만큼 (kIcpTurnWalk) 만 믿고 배운다
  void settle(const M3& icp, const M3& seen) {
    using namespace visual;
    const V3 moved = visual::log_so3(icp * visual::t(attitude));
    const M3 r = inverse3(seen + kIdentity), before = block();  // 1 rad⁻²: 아주 안 보이는 방향이 있어도 풀리게
    const V3 left = moved + r * (inverse3(before) * moved);
    const double walk = kIcpTurnWalk * kIcpTurnWalk * step_, turned = kIcpTurnGain * fastest * step_;
    apply(left, r, turning < kStillTurn ? walk : -1.0, walk + turned * turned);
    attitude = icp;
  }

 private:
  V3 slow_{};
  double noise_ = 0.0, step_ = 0.0;
  // 방향을 left 만큼 다르게 쟀다 (공분산 r). 이득을 그대로 넣는 Joseph 꼴이라 (bias 의 이득이 최적이 아니어도) 공분산이 음수가 되지 않는다.
  // for_bias · for_mount: bias 와 붙은 각도 (· 시각 차) 를 배울 때 더 있다고 보는 잡음 (rad²), 음수 = 안 배운다
  void apply(const V3& left, const M3& r, double for_bias, double for_mount) {
    using namespace visual;
    const auto extra = [&](int row) { return row < 3 ? 0.0 : row < 6 ? for_bias : for_mount; };
    const auto gain = [&](double more) { return inverse3(block() + r + std::max(0.0, more) * kIdentity); };
    const std::array<M3, 3> gains{gain(0.0), gain(for_bias), gain(for_mount)};
    std::array<double, kSize * 3> k{};
    for (int a = 0; a < kSize; ++a) {
      if (extra(a) < 0.0) continue;
      const M3& g = gains[static_cast<std::size_t>(std::min(a / 3, 2))];
      for (int b = 0; b < 3; ++b)
        for (int c = 0; c < 3; ++c) k[a * 3 + b] += at(a, c) * g[c * 3 + b];
    }
    std::array<double, kSize> dx{};
    for (int a = 0; a < kSize; ++a)
      for (int b = 0; b < 3; ++b) dx[a] += k[a * 3 + b] * left[b];
    attitude = orthonormal(visual::exp_so3(V3{dx[0], dx[1], dx[2]}) * attitude);
    for (int a = 0; a < 3; ++a) bias[a] += dx[a + 3];
    mount = orthonormal(visual::exp_so3(V3{dx[6], dx[7], dx[8]}) * mount), late += dx[9];
    // (I − K H) P (I − K H)ᵀ + K R Kᵀ, H = [I 0]
    std::array<double, kSize * kSize> half{}, next{};
    for (int a = 0; a < kSize; ++a)
      for (int b = 0; b < kSize; ++b) {
        half[a * kSize + b] = at(a, b);
        for (int c = 0; c < 3; ++c) half[a * kSize + b] -= k[a * 3 + c] * at(c, b);
      }
    for (int a = 0; a < kSize; ++a)
      for (int b = 0; b < kSize; ++b) {
        double v = half[a * kSize + b];
        for (int c = 0; c < 3; ++c) {
          v -= half[a * kSize + c] * k[b * 3 + c];
          for (int d = 0; d < 3; ++d) v += k[a * 3 + c] * r[c * 3 + d] * k[b * 3 + d];
          v += std::max(0.0, std::min(extra(a), extra(b))) * k[a * 3 + c] * k[b * 3 + c];
        }
        next[a * kSize + b] = v;
      }
    for (int a = 0; a < kSize; ++a)
      for (int b = 0; b < kSize; ++b) at(a, b) = 0.5 * (next[a * kSize + b] + next[b * kSize + a]);
  }

 public:
  [[nodiscard]] double sigma(int i) const { return std::sqrt(p[i * kSize + i]); }

  static M3 inverse3(const M3& m) {
    const V3 a{m[0], m[1], m[2]}, b{m[3], m[4], m[5]}, c{m[6], m[7], m[8]}, bc = visual::cross(b, c), ca = visual::cross(c, a), ab = visual::cross(a, b);
    const double d = 1.0 / visual::dot(a, bc);
    return {d * bc[0], d * ca[0], d * ab[0], d * bc[1], d * ca[1], d * ab[1], d * bc[2], d * ca[2], d * ab[2]};
  }

 private:
  std::array<double, kSize * kSize> p{};
  double& at(int a, int b) { return p[static_cast<std::size_t>(a * kSize + b)]; }
  [[nodiscard]] M3 block() const {
    M3 m;
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) m[a * 3 + b] = p[a * kSize + b];
    return m;
  }
  [[nodiscard]] V3 rate(double time) const {  // 이 시각의 각속도 (bias 뺀 것)
    using namespace visual;
    const auto next = std::lower_bound(samples.begin(), samples.end(), time, [](const ImuSample& s, double t) { return s.time < t; });
    if (next == samples.end()) return samples.back().gyro - bias;
    if (next == samples.begin()) return next->gyro - bias;
    const auto& a = *(next - 1);
    return a.gyro + ((time - a.time) / (next->time - a.time)) * (next->gyro - a.gyro) - bias;
  }
};

// 센서 자리의 이동 (지도 축): 자리 · 속도의 칼만 필터. 속도는 손에 든 사람의 것 (Singer 1970): 마구 바뀌고, 오래 못 보면 0 쪽으로 준다 —
// 안 보이는 쪽으로 잘못 잡은 속도가 끝없이 가지 않게. 못 본 동안 공분산이 자라, 다시 보이면 그만큼 ICP 를 따른다
class SensorMotion {
 public:
  V3 position{}, velocity{};

  void start(const V3& at) { position = at, velocity = {}, pp_ = scaled(1e-6), pv_ = {}, vv_ = scaled(kHandSpeed * kHandSpeed); }
  void advance(double dt) {
    using namespace visual;
    const double tau = 2.0 * kHandSpeed * kHandSpeed / (kHandWalk * kHandWalk), keep = std::exp(-dt / tau), reach = tau * (1.0 - keep), q = kHandWalk * kHandWalk;
    position = position + reach * velocity, velocity = keep * velocity;
    pp_ = pp_ + reach * (pv_ + visual::t(pv_)) + (reach * reach) * vv_ + scaled(q * dt * dt * dt / 3.0);
    pv_ = keep * (pv_ + reach * vv_) + scaled(q * dt * dt / 2.0);
    vv_ = (keep * keep) * vv_ + scaled(q * dt);
  }
  [[nodiscard]] M3 information() const { return GyroFilter::inverse3(pp_); }
  // 센서가 at 에 있다고 풀었다. seen: ICP 가 혼자 가진 이동의 정보 (m⁻²)
  void settle(const V3& at, const M3& seen) {
    using namespace visual;
    velocity = velocity + visual::t(pv_) * (information() * (at - position));
    position = at;
    const M3 gain = seen * GyroFilter::inverse3(pp_ * seen + kIdentity), pg = pp_ * gain, vg = visual::t(pv_) * gain;
    vv_ = vv_ + (-1.0) * (vg * pv_), pv_ = pv_ + (-1.0) * (pg * pv_), pp_ = pp_ + (-1.0) * (pg * pp_);
    pp_ = 0.5 * (pp_ + visual::t(pp_)), vv_ = 0.5 * (vv_ + visual::t(vv_));
  }
  // prior 없이 푼 자리로 잰다 (σ m). 자세는 그 자리 그대로다
  void measure(const V3& at, double sigma) {
    using namespace visual;
    const V3 y = GyroFilter::inverse3(pp_ + scaled(sigma * sigma)) * (at - position);
    settle(position + pp_ * y, scaled(1.0 / (sigma * sigma)));
    position = at;
  }
  // 못 맞췄다 · 자이로 없이 지났다
  void place(const V3& at) { position = at; }
  [[nodiscard]] const M3& covariance() const { return pp_; }  // 자리 (m²)
  // 가장 모르는 방향의 분산: 가장 작은 고유값의 방향은 −P 에서 찾는다
  [[nodiscard]] double widest() const {
    const V3 n = smallest_eigenvector(visual::operator*(-1.0, pp_));
    return dot(n, mul(pp_, n));
  }

 private:
  M3 pp_{}, pv_{}, vv_{};  // cov(자리, 자리) · cov(자리, 속도) · cov(속도, 속도)
  static M3 scaled(double s) { return {s, 0, 0, 0, s, 0, 0, 0, s}; }
};

struct IcpOdometry::Impl {
  explicit Impl(Options o) : options(o), pool(o.threads == 0 ? std::max(1U, std::thread::hardware_concurrency()) : o.threads) { select_device(); }

  // device: cuda → gpu → mps (want 부터), 못 쓰면 cpu. device_text = 고른 것 + 까닭
  void select_device() {
    if (options.device == "cpu") {
      device_text = "cpu (device: cpu)";
      return;
    }
#ifdef SRF_ENGINE_HAS_OPENCL
    std::string log;
    for (const auto& candidate : srf_engine::compute::opencl_devices(options.device, log)) {
      try {
        gpu = std::make_unique<detail::IcpOpenCl>(candidate.device, static_cast<int>(kPointsPerVoxel));
        device_text = candidate.kind + " (" + candidate.name + ")";
        return;
      } catch (const std::exception& error) {
        log += candidate.name + ": " + error.what() + " · ";
      }
    }
    device_text = "cpu (" + log + "→ cpu)";
#else
    device_text = "cpu (OpenCL 없이 빌드됨)";
#endif
  }

  Options options;
  WorkerPool pool;
  std::string device_text;
#ifdef SRF_ENGINE_HAS_OPENCL
  std::unique_ptr<detail::IcpOpenCl> gpu;
  std::vector<double> gpu_points;
  std::vector<float> gpu_points_float;
  std::vector<std::int32_t> gpu_out;
  GpuMirror mirrors[2];  // 0 = map, 1 = coarse_map
  std::vector<std::uint64_t> changed;
#endif
  Found found;

  // GPU 로 짝 찾기 한 번. 점 i 의 자세: alpha 가 없으면 begin, 있으면 begin · end 를 α_i 로 보간 (accumulate · accumulate_ct 와 같은 식).
  // GPU 가 없으면 nullptr — cpu 가 찾는다
  const Found* gpu_find(int slot, const std::vector<V3>& source, const std::vector<double>* alpha, const Pose& begin, const Pose& end, const Match& match) {
#ifdef SRF_ENGINE_HAS_OPENCL
    if (gpu == nullptr || slot < 0) return nullptr;
    gpu_points.resize(4 * source.size());
    const V3 turn = log_so3(mul(transpose(begin.rotation), end.rotation));
    const auto place = [&](std::size_t first, std::size_t last) {
      for (std::size_t i = first; i < last; ++i) {
        const Pose pose = alpha != nullptr ? interpolate(begin, turn, end, (*alpha)[i]) : begin;
        const V3 rotated = mul(pose.rotation, source[i]);
        double* p = &gpu_points[4 * i];
        p[0] = rotated[0] + pose.translation[0], p[1] = rotated[1] + pose.translation[1], p[2] = rotated[2] + pose.translation[2], p[3] = 0.0;
      }
    };
    if (alpha == nullptr) {  // 단단한 장: 곱 9 번이라 한 줄이 일꾼 깨우기보다 빠르다
      place(0, source.size());
    } else {
      const unsigned chunks = pool.size();
      pool.run([&](unsigned c) {
        const auto [first, last] = chunk(source.size(), c, chunks);
        place(first, last);
      });
    }
    gpu_points_float.assign(gpu_points.begin(), gpu_points.end());
    float ground_normal = static_cast<float>(kGroundNormal);  // float x < 이것 ⇔ x < kGroundNormal
    if (static_cast<double>(ground_normal) < kGroundNormal) ground_normal = std::nextafter(ground_normal, 2.0F);
    const detail::CorrespondInput in{static_cast<float>(match.gate * match.gate), match.reach, match.ground ? 1 : 0, ground_normal};
    try {
      gpu->correspond(slot, gpu_points_float, in, gpu_out);
    } catch (const std::exception& error) {
      drop_gpu(error);
      return nullptr;
    }
    found = {gpu_out.data(), gpu_points.data(), &mirrors[slot].voxels};
    return &found;
#else
    (void)slot, (void)source, (void)alpha, (void)begin, (void)end, (void)match;
    return nullptr;
#endif
  }
#ifdef SRF_ENGINE_HAS_OPENCL
  // 돌다가 GPU 가 실패하면 (메모리 모자람 · 장치 잃음) 그 뒤로는 cpu
  void drop_gpu(const std::exception& error) {
    gpu.reset();
    device_text = "cpu (GPU 오류: " + std::string(error.what()) + " → cpu)";
  }
#endif
  [[nodiscard]] bool has_gpu() const {
#ifdef SRF_ENGINE_HAS_OPENCL
    return gpu != nullptr;
#else
    return false;
#endif
  }
  VoxelMap map;
  V3 map_swept{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, coarse_swept = map_swept;  // 마지막으로 먼 칸을 버린 자리
  VoxelMap coarse_map;  // 같은 점을 굵은 복셀로 (거친 단계용)
  std::size_t map_points = 0;
  std::size_t coarse_points = 0;
  Pose pose;
  std::array<double, 6> velocity{};
  bool started = false;
  double stamp = 0.0;
  double model_sse = 0.0;
  int model_samples = 0;
  int correspondences = 0;
  V3 origin{};  // 이번 프레임의 센서 자리 (base 좌표)
  double last_alpha = 1.0;  // GenZ-ICP 섞기 비율 (마지막 반복)
  bool ground_used = false;
  Pose end_pose;        // 연속 시간: 이번 장 끝 자세 (pose 는 시작 = 구름 시각)
  Pose previous_begin;  // 연속 시간: 지난 장 시작 · 끝
  Pose previous_end;
  double previous_duration = 0.0;  // 지난 장 길이 (s)
  double floor_height = std::numeric_limits<double>::quiet_NaN();  // flat_floor: 첫 장 바닥 점 z 의 가운데 값 (odom)  // 이번 장에 LeGO-LOAM 바닥 단계를 돌렸다
  double frame_range = 1.0;  // 이번 프레임 점들의 평균 거리 (공분산 단위 맞추기 · 모델 오차)
  std::array<double, 36> hessian{};  // 마지막 고운 단계의 JᵀWJ (prior 빼고)
  double hessian_rms2 = 0.0;
  std::array<double, 36> covariance{};
  bool degenerate = false;
  double frame_dt = 0.0;  // 지난 장에서 이번 장까지 (s)
  GyroFilter gyro;
  SensorMotion motion;
  struct MotionPrior {
    M3 turn, move;  // 방향 · 센서 자리의 정보 (rad⁻², m⁻²)
  };
  std::optional<MotionPrior> motion_prior;  // 이번 장을 자이로로 푼다 (없으면 전과 같이)
  bool resting = false;          // zero_velocity_update: 이번 장은 멈춰 있다 (IMU)
  bool still = false;            // 가만히 서 있다 (자이로와 센서 자리의 속도로)
  M6 seen{};                     // 마지막 고운 반복에서 ICP 가 혼자 가진 정보 (잡음을 뺀 것, 자세의 단위)
  V3 slow_velocity{};            // 센서 자리의 속도에서 떨림을 고른 것 (지도 축, m/s)
  M6 follow{};            // solution_remapping: 고침 중 속도에 넣을 몫 (blend_step)

  [[nodiscard]] double sigma() const {
    const double adaptive = model_samples == 0 ? kInitialSigma : std::sqrt(model_sse / model_samples);
    return std::max(adaptive, options.voxel_size);
  }

  // level_to_floor — ICP 는 처음 좌표에서 그대로 돌고 (지도 · 자세 · 속도를 안 건드린다) 내보내는 자세에만 level 을 곱한다
  struct Floor {
    V3 up{};             // 안쪽 (처음) 좌표의 위
    double offset = 0.0;  // 바닥: up·x = offset
  };
  Pose level;   // odom_from_안쪽
  Pose output;  // 내보내는 자세 = level · pose
  bool leveled = false, just_leveled = false;
  double floor_checked = -std::numeric_limits<double>::infinity();
  std::vector<Floor> floors;  // 세우기 전: 연달아 나온 같은 답

  // 지금 센서 자리 (안쪽 좌표)
  [[nodiscard]] V3 sensor() const {
    const V3 s = mul(pose.rotation, origin);
    return {s[0] + pose.translation[0], s[1] + pose.translation[1], s[2] + pose.translation[2]};
  }

  // 폰이 붙은 각도를 걷다가 알았다 (set_imu_mount 가 늦게 불렸다): 지나온 장의 ICP 방향으로 bias 를 배운다 — 처음에 가만히 든 때가 거기 있다
  struct Past {
    double stamp;
    M3 rotation;
    double speed2;  // 떨림을 고른 속도²
  };
  std::vector<Past> past;
  void catch_up() {
    for (std::size_t i = 0; i < past.size(); ++i) {
      const double dt = i > 0 ? past[i].stamp - past[i - 1].stamp : 0.0;
      if (dt > 0.0 && gyro.advance(past[i - 1].stamp, past[i].stamp)) gyro.measure(past[i].rotation, dt, gyro.turning < kStillTurn && gyro.fastest < 4.0 * kStillTurn && past[i].speed2 < kStillSpeed * kStillSpeed);
      else gyro.attitude = past[i].rotation;
    }
    past.clear();
  }

  // 이번 장의 점 (base 좌표) 에서 바닥 평면을 찾는다: 굵은 지도의 면 법선을 후보로, 나란한 점이 가장 많은 평면을 고르고 그 점들로 다시 맞춘다.
  // 넓은 평면이고, 센서 아래 kFloorMinHeight – kFloorMaxHeight 이고, 이번 장 · 쌓인 지도에 그 아래가 거의 없어야 바닥이다
  std::optional<Floor> find_floor(const std::vector<V3>& points) const {
    struct Sample {
      V3 x, n;
      double width;  // 깊이 잡음의 폭
    };
    const V3 eye = sensor();
    const M3 to_base = transpose(pose.rotation);
    const double inverse_size = 1.0 / (kCoarseScale * options.voxel_size);
    std::vector<Sample> samples;
    std::size_t seen = 0;
    for (const V3& p : points) {
      const V3 r = mul(pose.rotation, p);
      const V3 x{r[0] + pose.translation[0], r[1] + pose.translation[1], r[2] + pose.translation[2]};
      const V3 ray{x[0] - eye[0], x[1] - eye[1], x[2] - eye[2]};
      const double range2 = dot(ray, ray);
      if (range2 > kFloorRange * kFloorRange) continue;
      ++seen;
      const auto v = voxel_of(x, inverse_size);
      const Voxel* cell = coarse_map.at(voxel_key(v[0], v[1], v[2]));
      if (cell == nullptr || !cell->has_normal) continue;
      V3 n{cell->normal[0], cell->normal[1], cell->normal[2]};
      if (dot(n, ray) > 0.0) n = {-n[0], -n[1], -n[2]};  // 센서 쪽을 보게
      samples.push_back({x, n, 0.015 + 0.01 * range2});
    }
    const std::size_t least = std::max<std::size_t>(50, static_cast<std::size_t>(kFloorShare * static_cast<double>(seen)));
    if (samples.size() < least) return std::nullopt;
    const auto plausible = [&](const V3& up, double offset) {  // 60° 넘게 숙였거나 옆으로 25° 넘게 기울었거나 손에 든 높이가 아니면 아니다
      if (mul(level.rotation, up)[2] < std::cos(kFloorOtherTilt)) return false;
      const V3 b = mul(to_base, up);
      const double height = dot(up, eye) - offset;
      return b[2] >= 0.5 && std::abs(b[1]) <= 0.42 && height >= kFloorMinHeight && height <= kFloorMaxHeight;
    };
    const auto on = [](const Sample& q, const Floor& f) { return dot(q.n, f.up) > kFloorNormal && std::abs(dot(q.x, f.up) - f.offset) < q.width; };
    Floor best;
    std::size_t most = 0;
    const std::size_t step = std::max<std::size_t>(1, samples.size() / 100);
    for (std::size_t i = 0; i < samples.size(); i += step) {
      const Floor f{samples[i].n, dot(samples[i].n, samples[i].x)};
      if (!plausible(f.up, f.offset)) continue;
      std::size_t count = 0;
      for (const Sample& q : samples) count += on(q, f);
      if (count > most) most = count, best = f;
    }
    if (most < least / 4) return std::nullopt;  // 후보는 법선 하나라 거칠다: 다시 맞추면 는다
    double spread = 0.0;
    for (int round = 0; round < 4; ++round) {
      double weight = 0.0;
      V3 mean{};
      M3 outer{};
      most = 0;
      for (const Sample& q : samples) {
        if (!on(q, best)) continue;
        ++most;
        const double w = 1.0 / (q.width * q.width);
        weight += w;
        for (int a = 0; a < 3; ++a) {
          mean[a] += w * q.x[a];
          for (int b = 0; b < 3; ++b) outer[a * 3 + b] += w * q.x[a] * q.x[b];
        }
      }
      if (most < 10) return std::nullopt;
      for (double& m : mean) m /= weight;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) outer[a * 3 + b] = outer[a * 3 + b] / weight - mean[a] * mean[b];
      V3 up = smallest_eigenvector(outer);
      if (dot(up, best.up) < 0.0) up = {-up[0], -up[1], -up[2]};
      best = {up, dot(up, mean)};
      const V3 e1 = tangent(up), e2 = cross(up, e1);
      const double a11 = dot(e1, mul(outer, e1)), a12 = dot(e1, mul(outer, e2)), a22 = dot(e2, mul(outer, e2));
      spread = std::sqrt(std::max(0.0, 0.5 * (a11 + a22 - std::sqrt((a11 - a22) * (a11 - a22) + 4.0 * a12 * a12))));
    }
    if (most < least || spread < kFloorSpread || !plausible(best.up, best.offset)) return std::nullopt;
    std::size_t below = 0;
    for (const Sample& q : samples) below += dot(q.x, best.up) - best.offset < -0.05 - 3.0 * q.width;
    if (static_cast<double>(below) > kFloorBelow * static_cast<double>(samples.size())) return std::nullopt;
    std::size_t around = 0;
    below = 0;
    for (const auto& [key, voxel] : coarse_map) {
      const auto& q = voxel.points.front().point;
      const V3 d{q[0] - eye[0], q[1] - eye[1], q[2] - eye[2]};
      if (dot(d, d) > kFloorRange * kFloorRange) continue;
      ++around;
      below += best.up[0] * q[0] + best.up[1] * q[1] + best.up[2] * q[2] - best.offset < (leveled ? -kFloorOther : -0.2);
    }
    if (static_cast<double>(below) > kFloorBelow * static_cast<double>(around)) return std::nullopt;
    return best;
  }

  // from 을 z 로 보내는 가장 작은 회전
  static M3 upright(const V3& from) {
    const V3 axis = cross(from, V3{0.0, 0.0, 1.0});
    const double s = std::sqrt(dot(axis, axis)), angle = std::atan2(s, from[2]);
    return s < 1e-12 ? M3{1, 0, 0, 0, 1, 0, 0, 0, 1} : exp_so3({axis[0] / s * angle, axis[1] / s * angle, axis[2] / s * angle});
  }

  // found 가 앞의 답들과 같은 자리면 모은다 (다르면 새로 센다). 연달아 kFloorAgree 번이면 true
  bool agree(const Floor& found) {
    const V3 eye = sensor();
    if (!floors.empty()) {
      const Floor& f = floors.front();
      if (dot(f.up, found.up) < std::cos(kFloorSameTilt) || std::abs(dot(f.up, eye) - f.offset - dot(found.up, eye) + found.offset) > kFloorSameHeight) floors.clear();
    }
    if (floors.size() < kFloorAgree) floors.push_back(found);
    return floors.size() >= kFloorAgree;
  }

  // 바닥을 연달아 같은 자리에서 보면 한 번 세우고 (처음 센서 자리의 x · y 와 처음 yaw 는 그대로), 그 뒤로는 천천히 밀림만 고친다 (지금 센서 자리를 축으로)
  void update_level(const std::vector<V3>& points, double stamp) {
    if (stamp - floor_checked < kFloorCheckPeriod) return;
    const double since = std::min(stamp - floor_checked, kFloorTimeConstant);
    floor_checked = stamp;
    const auto found = find_floor(points);
    if (!found) {
      floors.clear();
      return;
    }
    const V3 eye = sensor();
    if (leveled) {
      const V3 up = mul(level.rotation, found->up);  // odom 에서 본 위: (0, 0, 1) 이어야 한다
      const V3 e = mul(level.rotation, eye), now{e[0] + level.translation[0], e[1] + level.translation[1], e[2] + level.translation[2]};
      const double height = dot(found->up, eye) - found->offset - now[2];  // 잰 센서 높이 − odom 의 z
      if (up[2] < std::cos(kFloorTrackTilt) || std::abs(height) > kFloorTrackHeight) {  // 크게 다르다: 연달아 같은 답일 때만 믿는다 (ICP 가 빨리 돌다 기운 것)
        if (std::abs(height) > kFloorOther || !agree(*found)) return;
      } else {
        floors.clear();
      }
      const double gain = since / kFloorTimeConstant;
      const M3 all = upright(up);
      const V3 w = log_so3(all);
      const M3 turn = exp_so3({gain * w[0], gain * w[1], gain * w[2]});
      const V3 moved = mul(turn, now), kept = mul(turn, level.translation);
      level.rotation = mul(turn, level.rotation);
      for (int a = 0; a < 3; ++a) level.translation[a] = kept[a] + now[a] - moved[a];
      level.translation[2] += gain * height;
      level.rotation = to_rotation(to_quaternion(level.rotation));
      return;
    }
    if (!agree(*found)) return;
    Floor mean;
    for (const Floor& f : floors) {
      for (int a = 0; a < 3; ++a) mean.up[a] += f.up[a];
    }
    const double length = std::sqrt(dot(mean.up, mean.up));
    for (double& u : mean.up) u /= length;
    double height = 0.0;
    for (const Floor& f : floors) height += (dot(f.up, eye) - f.offset) / static_cast<double>(floors.size());
    level.rotation = upright(mean.up);
    level.rotation = mul(exp_so3({0.0, 0.0, -std::atan2(level.rotation[3], level.rotation[0])}), level.rotation);  // 처음 방향 (안쪽 x) 이 yaw 0
    const V3 start = mul(level.rotation, origin);  // 첫 장의 센서 자리 (안쪽 좌표 = 첫 장의 base): 그 x · y 가 그대로 남게
    level.translation = {origin[0] - start[0], origin[1] - start[1], height - dot(mean.up, eye)};
    leveled = true;
    floors.clear();
    // 이미 거의 바르다 (켤 때 바닥을 재고 시작했다): 지도를 버릴 일이 아니다 — 남은 것은 밀림처럼 천천히 고친다
    just_leveled = level.rotation[8] < std::cos(kFloorSameTilt) || std::abs(height - eye[2]) > kFloorSameHeight;
    if (!just_leveled) level = Pose{};
  }

  // 밝기 그림: 색 있는 구름을 센서 자리에서 다시 그린 것. 층 0 = 구름의 촘촘함, 층 1 = 반
  struct Picture {
    int width = 0, height = 0;
    double focal = 0.0, cx = 0.0, cy = 0.0;
    std::vector<float> light;  // NaN = 빈 칸
    std::vector<float> depth;  // 그 칸에 가장 가까이 떨어진 점의 z (0 = 없음). 층 0 만, photometric_depth_check 일 때만
  };
  struct KeyPoint {
    V3 x;  // 안쪽 (지도) 좌표
    float light;
  };
  std::array<Picture, 2> pictures;            // 이번 장
  std::array<std::vector<KeyPoint>, 2> keys;  // 열쇠 장의 결 있는 점
  Pose key_pose;
  std::vector<V3> source_normals;  // max_normal_angle: 이번 장의 맞출 점마다 (고운 단계의 점 목록과 같은 차례)
  M3 view{};  // 그림 축 (x 오른쪽 · y 아래 · z 앞) ← base

  static float at(const Picture& p, int x, int y) { return p.light[static_cast<std::size_t>(y) * static_cast<std::size_t>(p.width) + static_cast<std::size_t>(x)]; }

  void draw(const std::vector<std::array<float, 3>>& points, const std::vector<float>& shade, const Pose& base_from_sensor) {
    // 앞 = 점들의 평균 방향. 센서 축 그대로에 가장 가까운 축을 골라 깊이 그림의 줄 · 칸과 나란하게
    V3 mean{};
    for (std::size_t i = 0; i < points.size(); i += 16) {
      const double n = std::sqrt(static_cast<double>(points[i][0]) * points[i][0] + static_cast<double>(points[i][1]) * points[i][1] + static_cast<double>(points[i][2]) * points[i][2]);
      if (n > 0.0 && std::isfinite(n)) for (int a = 0; a < 3; ++a) mean[a] += points[i][static_cast<std::size_t>(a)] / n;
    }
    int f = 0;
    for (int a = 1; a < 3; ++a) if (std::abs(mean[a]) > std::abs(mean[f])) f = a;
    const int r = (f + 1) % 3, d = (f + 2) % 3;
    const double sign = mean[f] < 0.0 ? -1.0 : 1.0;
    const M3 back = transpose(base_from_sensor.rotation);  // sensor ← base
    for (int b = 0; b < 3; ++b) view[b] = back[r * 3 + b], view[3 + b] = back[d * 3 + b], view[6 + b] = sign * back[f * 3 + b];
    double left = 0.0, right = 0.0, top = 0.0, bottom = 0.0;
    std::size_t used = 0;
    std::vector<std::array<float, 4>> rays;  // tan x, tan y, 밝기, z
    rays.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      const double z = sign * points[i][static_cast<std::size_t>(f)];
      if (!(z > 0.05) || !(shade[i] > 0.0F)) continue;  // rgb 0 = 색 화각 밖의 점 (realsense allow_no_texture_points)
      const double u = points[i][static_cast<std::size_t>(r)] / z, v = points[i][static_cast<std::size_t>(d)] / z;
      if (!(std::abs(u) < 2.0 && std::abs(v) < 2.0)) continue;
      left = std::min(left, u), right = std::max(right, u), top = std::min(top, v), bottom = std::max(bottom, v), ++used;
      rays.push_back({static_cast<float>(u), static_cast<float>(v), shade[i], static_cast<float>(z)});
    }
    for (Picture& p : pictures) p = Picture{};
    if (used < 1000) return;
    Picture& p = pictures[0];
    p.focal = std::clamp(0.9 * std::sqrt(static_cast<double>(used) / ((right - left) * (bottom - top))), 60.0, 400.0);
    p.width = static_cast<int>((right - left) * p.focal) + 3, p.height = static_cast<int>((bottom - top) * p.focal) + 3;
    p.cx = 1.0 - left * p.focal, p.cy = 1.0 - top * p.focal;
    const std::size_t w = static_cast<std::size_t>(p.width), n = w * static_cast<std::size_t>(p.height);
    std::vector<float> sum(n, 0.0F), weight(n, 0.0F);
    std::vector<float> closest(options.photometric_depth_check ? n : 0, 0.0F);
    p.depth.assign(closest.size(), 0.0F);
    for (const auto& q : rays) {
      const double x = q[0] * p.focal + p.cx, y = q[1] * p.focal + p.cy;
      const int xi = static_cast<int>(x), yi = static_cast<int>(y);
      const float ax = static_cast<float>(x - xi), ay = static_cast<float>(y - yi);
      const std::size_t k = static_cast<std::size_t>(yi) * w + static_cast<std::size_t>(xi);
      if (xi < 0 || yi < 0 || xi + 1 >= p.width || yi + 1 >= p.height) continue;
      const float m[4]{(1 - ax) * (1 - ay), ax * (1 - ay), (1 - ax) * ay, ax * ay};
      const std::size_t c[4]{k, k + 1, k + w, k + w + 1};
      for (int j = 0; j < 4; ++j) sum[c[j]] += m[j] * q[2], weight[c[j]] += m[j];
      if (!closest.empty())
        for (int j = 0; j < 4; ++j)
          if (m[j] > closest[c[j]]) closest[c[j]] = m[j], p.depth[c[j]] = q[3];
    }
    const auto smooth = [](std::vector<float>& s, std::vector<float>& m, int width, int height) {  // [1 2 1]/4, 빈 칸은 빼고
      for (const std::ptrdiff_t step : {static_cast<std::ptrdiff_t>(1), static_cast<std::ptrdiff_t>(width)}) {
        const std::vector<float> s0 = s, m0 = m;
        const std::ptrdiff_t total = static_cast<std::ptrdiff_t>(width) * height;
        for (std::ptrdiff_t i = step; i + step < total; ++i)
          s[static_cast<std::size_t>(i)] = 0.25F * (s0[static_cast<std::size_t>(i - step)] + 2.0F * s0[static_cast<std::size_t>(i)] + s0[static_cast<std::size_t>(i + step)]),
                             m[static_cast<std::size_t>(i)] = 0.25F * (m0[static_cast<std::size_t>(i - step)] + 2.0F * m0[static_cast<std::size_t>(i)] + m0[static_cast<std::size_t>(i + step)]);
      }
    };
    const auto finish = [](Picture& q, const std::vector<float>& s, const std::vector<float>& m) {
      q.light.resize(s.size());
      for (std::size_t i = 0; i < s.size(); ++i) q.light[i] = m[i] > 0.4F ? s[i] / m[i] : std::numeric_limits<float>::quiet_NaN();
    };
    smooth(sum, weight, p.width, p.height);
    finish(p, sum, weight);
    Picture& h = pictures[1];
    h.width = p.width / 2, h.height = p.height / 2, h.focal = 0.5 * p.focal, h.cx = 0.5 * (p.cx - 0.5), h.cy = 0.5 * (p.cy - 0.5);
    std::vector<float> s2(static_cast<std::size_t>(h.width) * static_cast<std::size_t>(h.height)), m2(s2.size());
    for (int y = 0; y < h.height; ++y)
      for (int x = 0; x < h.width; ++x) {
        const std::size_t k = static_cast<std::size_t>(2 * y) * w + static_cast<std::size_t>(2 * x), o = static_cast<std::size_t>(y) * static_cast<std::size_t>(h.width) + static_cast<std::size_t>(x);
        s2[o] = 0.25F * (sum[k] + sum[k + 1] + sum[k + w] + sum[k + w + 1]), m2[o] = 0.25F * (weight[k] + weight[k + 1] + weight[k + w] + weight[k + w + 1]);
      }
    smooth(s2, m2, h.width, h.height);
    finish(h, s2, m2);
  }

  // 그림에서 밝기와 기울기 (칸마다). 이웃이 비면 false
  static bool sample(const Picture& p, double x, double y, double& light, double& gx, double& gy) {
    const int xi = static_cast<int>(std::floor(x)), yi = static_cast<int>(std::floor(y));
    if (xi < 1 || yi < 1 || xi + 2 >= p.width || yi + 2 >= p.height) return false;
    const double ax = x - xi, ay = y - yi;
    const auto blend = [&](int dx, int dy) {
      return (1 - ay) * ((1 - ax) * at(p, xi + dx, yi + dy) + ax * at(p, xi + 1 + dx, yi + dy)) + ay * ((1 - ax) * at(p, xi + dx, yi + 1 + dy) + ax * at(p, xi + 1 + dx, yi + 1 + dy));
    };
    light = blend(0, 0), gx = 0.5 * (blend(1, 0) - blend(-1, 0)), gy = 0.5 * (blend(0, 1) - blend(0, -1));
    return std::isfinite(light) && std::isfinite(gx) && std::isfinite(gy);
  }

  // reject_free_space_points: 최근 장들이 그 너머를 본 자리에 나타난 점은 그동안 들어온 것 (걸어오는 사람) 이다. 맞추기에도 지도에도 안 쓴다
  struct SeenDepth {
    Pose pose;
    M3 view{};  // 광학 축 (x 오른쪽 · y 아래 · z 앞)
    V3 eye{};
    std::vector<float> depth;  // 칸마다 가장 가까운 깊이, 0 = 못 봄
  };
  static constexpr int kSeenWidth = 120, kSeenHeight = 80;
  static constexpr std::size_t kSeenFrames = 5;
  std::deque<SeenDepth> seen_depths;
  [[nodiscard]] double seen_focal() const { return 0.8 / std::max(0.005, options.depth_filter_angle); }  // 시선 평균의 칸보다 조금 성기게: 구멍이 없게

  void remember_depth(const std::vector<V3>& points, const M3& view) {
    SeenDepth k{pose, view, origin, std::vector<float>(static_cast<std::size_t>(kSeenWidth * kSeenHeight), 0.0F)};
    const double focal = seen_focal();
    for (const V3& p : points) {
      const V3 y = mul(view, V3{p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]});
      if (!(y[2] > 0.05)) continue;
      const int u = static_cast<int>(focal * y[0] / y[2] + kSeenWidth / 2), v = static_cast<int>(focal * y[1] / y[2] + kSeenHeight / 2);
      if (u < 0 || v < 0 || u >= kSeenWidth || v >= kSeenHeight) continue;
      float& d = k.depth[static_cast<std::size_t>(v * kSeenWidth + u)];
      if (d == 0.0F || y[2] < d) d = static_cast<float>(y[2]);
    }
    seen_depths.push_back(std::move(k));
    if (seen_depths.size() > kSeenFrames) seen_depths.pop_front();
  }

  [[nodiscard]] bool was_free(const V3& p, const Pose& at) const {
    const V3 r = mul(at.rotation, p);
    const double focal = seen_focal();
    for (const SeenDepth& k : seen_depths) {
      const V3 b = mul(transpose(k.pose.rotation), V3{r[0] + at.translation[0] - k.pose.translation[0], r[1] + at.translation[1] - k.pose.translation[1], r[2] + at.translation[2] - k.pose.translation[2]});
      const V3 y = mul(k.view, V3{b[0] - k.eye[0], b[1] - k.eye[1], b[2] - k.eye[2]});
      if (!(y[2] > 0.05)) continue;
      const double x0 = focal * y[0] / y[2] + kSeenWidth / 2, y0 = focal * y[1] / y[2] + kSeenHeight / 2;
      if (!(x0 >= 1.0 && y0 >= 1.0 && x0 < kSeenWidth - 1 && y0 < kSeenHeight - 1)) continue;
      const int u = static_cast<int>(x0), v = static_cast<int>(y0);
      double nearest = std::numeric_limits<double>::infinity();
      bool blind = false;  // 못 본 칸이 섞이면 모른다
      for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i) {
          const float d = k.depth[static_cast<std::size_t>((v + j) * kSeenWidth + u + i)];
          if (d == 0.0F) blind = true;
          nearest = std::min(nearest, static_cast<double>(d));
        }
      // 두 깊이의 잡음 3σ + 칸 둘보다 더 앞이면 그때는 빈 자리였다
      if (!blind && y[2] < nearest - 3.0 * options.depth_noise * (nearest * nearest + y[2] * y[2]) - 2.0 * options.voxel_size) return true;
    }
    return false;
  }

  // photometric_depth_check: 그림 축의 점 y 를 앞의 것이 가렸다 (둘레 네 칸에 보이는 것이 모두 다른 거리이고, 가장 가까운 것이 앞이다).
  // 더 먼 것이 보일 때는 남긴다: 자세가 아직 덜 맞아 앞 물체의 가장자리 점이 뒤에 비친 것이라, 버리면 자세를 당길 짝이 사라진다
  [[nodiscard]] bool hidden(const V3& y) const {
    const Picture& p = pictures[0];
    if (p.depth.empty()) return false;
    const int x0 = static_cast<int>(std::floor(p.focal * y[0] / y[2] + p.cx)), y0 = static_cast<int>(std::floor(p.focal * y[1] / y[2] + p.cy));
    if (x0 < 0 || y0 < 0 || x0 + 1 >= p.width || y0 + 1 >= p.height) return false;
    const double tolerance = 0.05 + 3.0 * options.depth_noise * y[2] * y[2];
    double nearest = std::numeric_limits<double>::infinity();
    for (int j = 0; j < 4; ++j) {
      const float z = p.depth[static_cast<std::size_t>(y0 + j / 2) * static_cast<std::size_t>(p.width) + static_cast<std::size_t>(x0 + j % 2)];
      if (!(z > 0.0F)) continue;
      if (std::abs(z - y[2]) < tolerance) return false;
      nearest = std::min(nearest, static_cast<double>(z));
    }
    return nearest < y[2];
  }

  // 이번 장을 열쇠 장으로 삼는다: 결 (밝기 기울기) 이 있는 점만
  void take_key(const std::vector<V3>& points) {
    key_pose = pose;
    for (int level = 0; level < 2; ++level) {
      const Picture& p = pictures[static_cast<std::size_t>(level)];
      std::vector<KeyPoint>& out = keys[static_cast<std::size_t>(level)];
      out.clear();
      if (p.light.empty()) continue;
      std::vector<char> taken(p.light.size(), 0);
      for (const V3& q : points) {
        const V3 y = mul(view, V3{q[0] - origin[0], q[1] - origin[1], q[2] - origin[2]});
        if (!(y[2] > 0.05)) continue;
        const double u = p.focal * y[0] / y[2] + p.cx, v = p.focal * y[1] / y[2] + p.cy;
        double light = 0.0, gx = 0.0, gy = 0.0;
        if (!sample(p, u, v, light, gx, gy) || gx * gx + gy * gy < kPictureEdge * kPictureEdge) continue;
        char& t = taken[static_cast<std::size_t>(v) * static_cast<std::size_t>(p.width) + static_cast<std::size_t>(u)];
        if (t != 0) continue;
        t = 1;
        const V3 r = mul(pose.rotation, q);
        out.push_back({{r[0] + pose.translation[0], r[1] + pose.translation[1], r[2] + pose.translation[2]}, static_cast<float>(light)});
      }
      if (out.size() > kPictureMost) {
        for (std::size_t i = 0; i < kPictureMost; ++i) out[i] = out[i * out.size() / kPictureMost];
        out.resize(kPictureMost);
      }
    }
  }

  // 열쇠 장의 점을 지금 자세에서 그림에 비춰 밝기 차를 정규방정식에 더한다 (Steinbrücker 2011 · ElasticFusion 의 E = E_icp + w·E_rgb).
  // 크기는 ICP 의 kPictureShare 배까지: 깊이가 잘 보는 방향은 지도가, 못 보는 방향 (맨벽의 옆 · 법선 둘레) 은 영상이 정한다
  void add_picture(const Pose& estimate, int level, double kernel, Accumulator& total) const {
    const Picture& p = pictures[static_cast<std::size_t>(level)];
    const std::vector<KeyPoint>& key = keys[static_cast<std::size_t>(level)];
    if (p.light.empty() || key.size() < kPictureLeast) return;
    struct Row {
      std::array<double, 6> j;
      double now, then;
    };
    std::vector<Row> rows;
    rows.reserve(key.size());
    const M3 back = transpose(estimate.rotation);
    for (const KeyPoint& k : key) {
      const V3 q{k.x[0] - estimate.translation[0], k.x[1] - estimate.translation[1], k.x[2] - estimate.translation[2]};
      const V3 b = mul(back, q), y = mul(view, V3{b[0] - origin[0], b[1] - origin[1], b[2] - origin[2]});
      if (!(y[2] > 0.05) || hidden(y)) continue;
      double light = 0.0, gx = 0.0, gy = 0.0;
      if (!sample(p, p.focal * y[0] / y[2] + p.cx, p.focal * y[1] / y[2] + p.cy, light, gx, gy)) continue;
      gx *= p.focal / y[2], gy *= p.focal / y[2];
      const V3 g = mul(estimate.rotation, mul(transpose(view), V3{gx, gy, -(gx * y[0] + gy * y[1]) / y[2]}));
      const V3 turn = cross(q, g);
      rows.push_back({{-g[0], -g[1], -g[2], -turn[0], -turn[1], -turn[2]}, light, static_cast<double>(k.light)});
    }
    if (rows.size() < kPictureLeast) return;
    // 노출: 지금 = gain · 그때 + offset. 자동 노출은 배율을 바꾼다 — 덧셈만 지우면 밝아지는 동안 그것을 움직임으로 안다
    double gain = 1.0, offset = 0.0, a11 = 0.0, a12 = 0.0, a22 = 0.0;
    const auto soft = [&](const Row& row, double width) {
      const double r = row.now - gain * row.then - offset, s = 1.0 / (1.0 + r * r / (9.0 * width * width));
      return s * s;
    };
    for (int round = 0; round < 4; ++round) {
      double b1 = 0.0, b2 = 0.0;
      a11 = a12 = a22 = 0.0;
      for (const Row& row : rows) {
        const double w = round == 0 ? 1.0 : soft(row, round < 3 ? 2.0 * kPictureNoise : kPictureNoise);
        a11 += w * row.then * row.then, a12 += w * row.then, a22 += w, b1 += w * row.then * row.now, b2 += w * row.now;
      }
      const double det = a11 * a22 - a12 * a12;
      if (!(det > 1e-9 * a11 * a22)) return;
      gain = (a22 * b1 - a12 * b2) / det, offset = (a11 * b2 - a12 * b1) / det;
    }
    if (!(gain > 0.3 && gain < 3.0)) return;
    M6 h{};
    V6 g{}, j1{}, j2{};
    a11 = a12 = a22 = 0.0;
    double r1 = 0.0, r2 = 0.0;
    for (const Row& row : rows) {
      const double r = row.now - gain * row.then - offset, w = soft(row, kPictureNoise);
      a11 += w * row.then * row.then, a12 += w * row.then, a22 += w, r1 += w * row.then * r, r2 += w * r;
      for (int a = 0; a < 6; ++a) {
        const double j = row.j[static_cast<std::size_t>(a)];
        g[a] += w * j * r, j1[a] += w * j * row.then, j2[a] += w * j;
        for (int b = 0; b < 6; ++b) h[a * 6 + b] += w * j * row.j[static_cast<std::size_t>(b)];
      }
    }
    const double det = a11 * a22 - a12 * a12;
    if (!(det > 1e-9 * a11 * a22)) return;
    for (int a = 0; a < 6; ++a) {  // 배율 · 덧셈을 소거한다 (슈어)
      const double k1 = (a22 * j1[a] - a12 * j2[a]) / det, k2 = (a11 * j2[a] - a12 * j1[a]) / det;
      g[a] -= k1 * r1 + k2 * r2;
      for (int b = 0; b < 6; ++b) h[a * 6 + b] -= k1 * j1[b] + k2 * j2[b];
    }
    const double arm = std::max(frame_range, 0.5);
    double mine = 0.0, theirs = 0.0;
    for (int a = 0; a < 6; ++a) {
      const double unit = a < 3 ? 1.0 : 1.0 / (arm * arm);
      mine += unit * h[a * 7], theirs += unit * total.jtj[a * 7];
    }
    if (!(mine > 0.0)) return;
    const double weight = std::min(kernel * kernel / (kPictureNoise * kPictureNoise), kPictureShare * theirs / mine);
    for (int a = 0; a < 6; ++a) {
      total.jtr[a] += weight * g[a];
      for (int b = 0; b < 6; ++b) total.jtj[a * 6 + b] += weight * h[a * 6 + b];
    }
  }

  // 건물의 면: 이번 장 (base 좌표) 의 큰 평면
  struct Face {
    V3 normal, center;
    M3 scatter;    // 점들의 흩어짐 (평균 뺀 공분산)
    double count;  // 점 수
  };
  std::vector<Face> faces;

  static std::vector<Face> find_faces(const std::vector<V3>& points, const V3& eye) {
    struct Patch {
      V3 mean{}, normal{};
      M3 outer{};
      int count = 0;
      bool flat = false;
    };
    std::unordered_map<std::uint64_t, Patch> grid;
    for (const V3& p : points) {
      const V3 ray{p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]};
      if (dot(ray, ray) > kFaceRange * kFaceRange) continue;
      const auto v = voxel_of(p, 1.0 / kFacePatch);
      Patch& c = grid[voxel_key(v[0], v[1], v[2])];
      ++c.count;
      for (int a = 0; a < 3; ++a) {
        c.mean[a] += p[a];
        for (int b = 0; b < 3; ++b) c.outer[a * 3 + b] += p[a] * p[b];
      }
    }
    std::vector<Patch> patches;
    double seen = 0.0;
    for (auto& [key, c] : grid) {
      seen += c.count;
      if (c.count < 6) continue;
      M3 cov{};
      for (double& m : c.mean) m /= c.count;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) cov[a * 3 + b] = c.outer[a * 3 + b] / c.count - c.mean[a] * c.mean[b];
      c.normal = smallest_eigenvector(cov);
      const double thin = dot(c.normal, mul(cov, c.normal)), all = cov[0] + cov[4] + cov[8];
      const V3 ray{c.mean[0] - eye[0], c.mean[1] - eye[1], c.mean[2] - eye[2]};
      if (thin > 0.05 * all) continue;
      if (dot(c.normal, ray) > 0.0) c.normal = {-c.normal[0], -c.normal[1], -c.normal[2]};
      patches.push_back(c);
    }
    std::sort(patches.begin(), patches.end(), [](const Patch& a, const Patch& b) { return a.count != b.count ? a.count > b.count : a.mean < b.mean; });
    std::vector<Face> out;
    std::vector<char> used(patches.size(), 0);
    for (int round = 0; round < 4; ++round) {
      const auto on = [&](const Patch& c, const V3& n, const V3& x) {
        const V3 ray{c.mean[0] - eye[0], c.mean[1] - eye[1], c.mean[2] - eye[2]}, d{c.mean[0] - x[0], c.mean[1] - x[1], c.mean[2] - x[2]};
        return dot(c.normal, n) > 0.94 && std::abs(dot(d, n)) < 0.02 + 0.006 * dot(ray, ray);
      };
      Face best{};
      for (std::size_t i = 0; i < patches.size() && i < 80; ++i) {
        if (used[i]) continue;
        double n = 0.0;
        for (std::size_t k = 0; k < patches.size(); ++k) n += !used[k] && on(patches[k], patches[i].normal, patches[i].mean) ? patches[k].count : 0;
        if (n > best.count) best = {patches[i].normal, patches[i].mean, {}, n};
      }
      if (best.count < kFaceShare * seen || best.count < 50) break;
      for (int refit = 0; refit < 3; ++refit) {
        V3 mean{};
        M3 outer{};
        double n = 0.0;
        for (std::size_t k = 0; k < patches.size(); ++k) {
          if (used[k] || !on(patches[k], best.normal, best.center)) continue;
          n += patches[k].count;
          for (int a = 0; a < 3; ++a) mean[a] += patches[k].count * patches[k].mean[a];
          for (int a = 0; a < 9; ++a) outer[a] += patches[k].outer[a];
        }
        if (n < 50) break;
        for (double& m : mean) m /= n;
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) outer[a * 3 + b] = outer[a * 3 + b] / n - mean[a] * mean[b];
        V3 normal = smallest_eigenvector(outer);
        if (dot(normal, best.normal) < 0.0) normal = {-normal[0], -normal[1], -normal[2]};
        best = {normal, mean, outer, n};
      }
      for (std::size_t k = 0; k < patches.size(); ++k) used[k] = used[k] || on(patches[k], best.normal, best.center);
      out.push_back(best);
    }
    return out;
  }

  // 바닥 · 천장은 수평, 벽은 수직: 기울기 (roll · pitch) 만 잡는 항을 정규방정식에 더한다
  void add_upright(const Pose& estimate, Accumulator& total) const {
    const V3 up{level.rotation[6], level.rotation[7], level.rotation[8]};  // 안쪽 좌표에서 본 위
    const auto pull = [&](const V3& along, double residual, double weight) {
      const double soft = 1.0 / (1.0 + residual * residual / (0.25 * kFaceTilt * kFaceTilt));
      weight *= soft * soft;
      for (int a = 0; a < 3; ++a) {
        total.jtr[a + 3] += weight * along[a] * residual;
        for (int b = 0; b < 3; ++b) total.jtj[(a + 3) * 6 + b + 3] += weight * along[a] * along[b];
      }
    };
    for (const Face& f : faces) {
      const V3 n = mul(estimate.rotation, f.normal);
      const double rise = dot(n, up);
      if (std::abs(rise) > std::cos(kFaceTilt)) {
        const V3 e1 = tangent(up), e2 = cross(up, e1);
        for (const V3& e : {e1, e2}) {
          const V3 q = mul(transpose(estimate.rotation), e);
          pull(cross(n, e), dot(n, e), f.count * dot(q, mul(f.scatter, q)));
        }
      } else if (std::abs(rise) < std::sin(kFaceTilt)) {
        const V3 q = mul(transpose(estimate.rotation), up);
        pull(cross(n, up), rise, f.count * dot(q, mul(f.scatter, q)));
      }
    }
  }

  // 일정 속도 (base 좌표 twist) 로 dt 만큼 간 자세
  [[nodiscard]] Pose predict(double dt) const {
    Pose delta;
    delta.rotation = exp_so3({velocity[3] * dt, velocity[4] * dt, velocity[5] * dt});
    delta.translation = {velocity[0] * dt, velocity[1] * dt, velocity[2] * dt};
    return compose(pose, delta);
  }

  // CT-ICP 고운 단계: begin · end 를 같이 고친다. 장 사이 정규화 (β 0.001, 짝 수로 키운다):
  //   이어짐 β_loc·|t_begin − 지난 t_end|² · β_ori·|log(R_begin 지난 R_endᵀ)|², 등속 β_cv·|(t_end − t_begin) − (지난 t_end − 지난 t_begin)|²
  CtAccumulator gauss_newton_ct(const std::vector<V3>& source, const std::vector<double>& alpha, Pose& begin, Pose& end, double sigma) {
    const Match match{3.0 * sigma, sigma / 3.0, 1, options.depth_noise, origin};
    const unsigned chunks = pool.size();
    std::vector<CtAccumulator> parts(chunks);
    CtAccumulator total;
    const Pose start_begin = begin, start_end = end;
    for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
      const Found* gpu_found = gpu_find(0, source, &alpha, begin, end, match);
      pool.run([&](unsigned c) {
        const auto [first, last] = chunk(source.size(), c, chunks);
        parts[c] = accumulate_ct(map, options.voxel_size, source, alpha, begin, end, first, last, match, gpu_found);
      });
      total = CtAccumulator{};
      for (const CtAccumulator& part : parts) {
        for (int i = 0; i < 144; ++i) total.h[i] += part.h[i];
        for (int i = 0; i < 12; ++i) total.g[i] += part.g[i];
        total.residual2 += part.residual2;
        total.count += part.count;
      }
      if (total.count < kMinCorrespondences) break;
      double trace = 0.0;
      for (int x = 0; x < 12; ++x) {
        for (int y = 0; y < x; ++y) total.h[x * 12 + y] = total.h[y * 12 + x];
        trace += total.h[x * 12 + x];
      }
      hessian = {};
      for (int x = 0; x < 6; ++x)
        for (int y = 0; y < 6; ++y) hessian[x * 6 + y] = total.h[x * 12 + y] + total.h[(x + 6) * 12 + y + 6];  // 공분산: 두 자세를 하나로 본다
      hessian_rms2 = total.residual2 / total.count;
      std::array<double, 144> h = total.h;
      std::array<double, 12> b{};
      for (int x = 0; x < 12; ++x) b[x] = -total.g[x];
      const double n = total.count;
      const V3 ori = log_so3(mul(begin.rotation, transpose(previous_end.rotation)));
      for (int a = 0; a < 3; ++a) {
        h[(a + 3) * 12 + a + 3] += kCtOrientation * n, b[a + 3] -= kCtOrientation * n * ori[a];  // 회전 이어짐: R_begin ≈ 지난 R_end
        const double loc = begin.translation[a] - previous_end.translation[a];
        const double vel = (end.translation[a] - begin.translation[a]) - (previous_end.translation[a] - previous_begin.translation[a]);
        h[a * 12 + a] += kCtLocation * n, b[a] -= kCtLocation * n * loc;
        // 등속: ∂/∂t_begin = −1, ∂/∂t_end = +1
        h[a * 12 + a] += kCtVelocity * n, h[(a + 6) * 12 + a + 6] += kCtVelocity * n;
        h[a * 12 + a + 6] -= kCtVelocity * n, h[(a + 6) * 12 + a] -= kCtVelocity * n;
        b[a] += kCtVelocity * n * vel, b[a + 6] -= kCtVelocity * n * vel;
      }
      // 약한 prior (처음 추정 쪽): 안 보이는 방향이 떠다니지 않게
      const double prior = kPrior * trace / 12.0 + 1e-12;
      const V3 tb = log_so3(mul(begin.rotation, transpose(start_begin.rotation))), te = log_so3(mul(end.rotation, transpose(start_end.rotation)));
      for (int a = 0; a < 3; ++a) {
        b[a] -= prior * (begin.translation[a] - start_begin.translation[a]), b[a + 3] -= prior * tb[a];
        b[a + 6] -= prior * (end.translation[a] - start_end.translation[a]), b[a + 9] -= prior * te[a];
      }
      for (int x = 0; x < 12; ++x) h[x * 12 + x] += prior;
      std::array<double, 12> delta{};
      bool finite = solve<12>(h, b, delta);
      for (double d : delta) finite = finite && std::isfinite(d);
      if (!finite) {
        total.count = -1;
        break;
      }
      begin.rotation = mul(exp_so3({delta[3], delta[4], delta[5]}), begin.rotation);
      end.rotation = mul(exp_so3({delta[9], delta[10], delta[11]}), end.rotation);
      for (int a = 0; a < 3; ++a) begin.translation[a] += delta[a], end.translation[a] += delta[a + 6];
      double norm = 0.0;
      for (double d : delta) norm += d * d;
      if (std::sqrt(norm) < options.convergence) break;
    }
    return total;
  }

  // Gauss-Newton 으로 estimate 를 고친다. 반환: 마지막 반복의 정규방정식 (짝 수 · 잔차). 풀 수 없으면 count = -1
  Accumulator gauss_newton(const VoxelMap& map, double voxel_size, const std::vector<V3>& source, const Pose& prediction, Pose& estimate, double sigma,
                           int reach, double convergence, int fine = 0, const std::array<bool, 6>& free = kAllDof, bool ground = false,
                           bool wheel = false, const std::vector<float>* shade = nullptr, std::size_t geometry = 0) {
    Match match{3.0 * sigma, sigma / 3.0, reach, options.depth_noise, origin, options.adaptive_weight};
    double beta = -1.0;  // Kinematic-ICP: 바퀴 예측에서의 평균 잔차² 의 역수 (첫 반복에서 정한다)
    match.ground = ground;
    match.plain = wheel;
    match.noise = (options.solution_remapping || motion_prior) && !wheel;
    if (shade != nullptr) match.shade = shade, match.geometry = geometry, match.color_noise = options.color_noise;
    if (ground && options.flat_floor) match.floor_height = floor_height;
    if (options.max_normal_angle > 0.0 && &map == &this->map && !ground && source_normals.size() == source.size()) match.normals = &source_normals, match.least_facing = std::cos(options.max_normal_angle);
    const unsigned chunks = pool.size();
    std::vector<Accumulator> parts(chunks);
    Accumulator total;
    // 짝 찾기만 GPU 로 (고운 · 굵은 지도 둘 다 올려 둔다), 잔차 · 가중 · 합은 아래 cpu 길 그대로
    const int slot = &map == &this->map ? 0 : &map == &coarse_map ? 1 : -1;
    for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
      const Found* gpu_found = gpu_find(slot, source, nullptr, estimate, estimate, match);
      pool.run([&](unsigned c) {
        const auto [begin, end] = chunk(source.size(), c, chunks);
        parts[c] = accumulate(map, voxel_size, source, estimate, begin, end, match, gpu_found);
      });
      total = Accumulator{};
      for (const Accumulator& part : parts) {  // 순서대로 더해 결과가 늘 같다
        for (int i = 0; i < 36; ++i) total.jtj[i] += part.jtj[i], total.point_jtj[i] += part.point_jtj[i], total.plain_jtj[i] += part.plain_jtj[i];
        for (int i = 0; i < 6; ++i) total.jtr[i] += part.jtr[i], total.point_jtr[i] += part.point_jtr[i], total.plain_jtr[i] += part.plain_jtr[i];
        for (int i = 0; i < 36; ++i) total.noise[i] += part.noise[i];
        for (int i = 0; i < 6; ++i) total.jb[i] += part.jb[i];
        total.bb += part.bb, total.br += part.br;
        total.nearest2 += part.nearest2;
        total.residual2 += part.residual2;
        total.count += part.count;
        total.point_count += part.point_count;
      }
      if (match.adaptive && total.count + total.point_count > 0) {  // GenZ-ICP: H = α·H_plane + (1−α)·H_point, α = 평면 짝 비율
        const double alpha = static_cast<double>(total.count) / (total.count + total.point_count);
        for (int i = 0; i < 36; ++i) total.jtj[i] = alpha * total.jtj[i] + (1.0 - alpha) * total.point_jtj[i];
        for (int i = 0; i < 6; ++i) total.jtr[i] = alpha * total.jtr[i] + (1.0 - alpha) * total.point_jtr[i];
        last_alpha = alpha;
      }
      if (total.count + total.point_count < kMinCorrespondences) break;
      if (total.bb > 0.0)  // 노출 차 b 를 소거한다 (슈어)
        for (int a = 0; a < 6; ++a) {
          total.jtr[a] -= total.jb[a] * total.br / total.bb;
          for (int b = a; b < 6; ++b) total.jtj[a * 6 + b] -= total.jb[a] * total.jb[b] / total.bb;
        }
      if (fine == 1) hessian = total.jtj, hessian_rms2 = total.residual2 / std::max(1, total.count);
      if (fine == 2) {  // 두 단계 (LeGO-LOAM): 바닥 단계의 헤시안에 더한다
        for (int i = 0; i < 36; ++i) hessian[i] += total.jtj[i];
        hessian_rms2 = std::max(hessian_rms2, total.residual2 / std::max(1, total.count));
      }
      double trace = 0.0;
      for (int a = 0; a < 6; ++a) {
        for (int b = 0; b < a; ++b) total.jtj[a * 6 + b] = total.jtj[b * 6 + a];
        trace += total.jtj[a * 6 + a];
      }
      if (wheel) {  // Kinematic-ICP (Guadagnino et al. 2025): 몸 좌표 (앞으로 d, 돌기 θ) 두 개만 푼다 — 바퀴 로봇은 옆 · 위로 못 간다
        // 원본처럼 가중 (커널) 없이 JᵀJ/N, Jᵀr/N 에 β 를 더한다. 원본은 점대점, 여기는 점대면 잔차 (지도 법선) — β 는 원본처럼 가장 가까운 점까지 거리²
        const M3& R = estimate.rotation;
        const std::array<std::array<double, 6>, 2> basis{{{R[0], R[3], R[6], 0, 0, 0}, {0, 0, 0, R[2], R[5], R[8]}}};  // [R·x̂; 0], [0; R·ẑ]
        std::array<double, 36> plain = total.plain_jtj;
        for (int a = 0; a < 6; ++a)
          for (int b = 0; b < a; ++b) plain[a * 6 + b] = plain[b * 6 + a];
        const double n = std::max(1, total.count);
        double h[4]{}, g[2]{};
        for (int u = 0; u < 2; ++u) {
          for (int a = 0; a < 6; ++a) g[u] += basis[u][a] * total.plain_jtr[a] / n;
          for (int v = 0; v < 2; ++v)
            for (int a = 0; a < 6; ++a)
              for (int b = 0; b < 6; ++b) h[u * 2 + v] += basis[u][a] * plain[a * 6 + b] * basis[v][b] / n;
        }
        if (beta < 0.0) beta = 1.0 / (total.nearest2 / n + std::numeric_limits<double>::min());  // 바퀴 추정에서 (첫 반복)
        h[0] += beta;  // Ω = diag(β, 0): 앞뒤 (d) 만 바퀴 쪽으로 붙든다
        const double det = h[0] * h[3] - h[1] * h[2];
        if (!(std::abs(det) > 1e-18)) {
          total.count = -1;
          break;
        }
        const double d = -(h[3] * g[0] - h[1] * g[1]) / det, theta = -(h[0] * g[1] - h[2] * g[0]) / det;
        // 외바퀴 (unicycle) 호: (d·sinθ/θ, d·(1 − cosθ)/θ, θ)
        const double sinc = std::abs(theta) < 1e-9 ? 1.0 : std::sin(theta) / theta, cosc = std::abs(theta) < 1e-9 ? 0.0 : (1.0 - std::cos(theta)) / theta;
        const V3 step = mul(R, V3{d * sinc, d * cosc, 0.0});
        for (int a = 0; a < 3; ++a) estimate.translation[a] += step[a];
        estimate.rotation = mul(R, exp_so3({0.0, 0.0, theta}));
        if (std::hypot(d, theta) < convergence) break;
        continue;
      }
      if (options.photometric) add_picture(estimate, fine == 0 ? 1 : 0, match.kernel, total);
      if (options.level_to_planes && leveled) add_upright(estimate, total);
      if (motion_prior) {  // 잡음을 뺀 ICP 의 정보 + 자이로 · 이동의 prior (FAST-LIO, Xu & Zhang 2021)
        V6 gradient{}, clean_g{}, step{};
        M6 clean{};
        for (int a = 0; a < 6; ++a) gradient[a] = -total.jtr[a];
        bool finite = remove_noise(total.jtj, total.noise, gradient, free, {1, 1, 1, 1, 1, 1}, kImuNoiseMargin, clean, clean_g);
        const double unit = 1.0 / (kPointSigma * kPointSigma);
        for (double& v : clean) v *= unit;
        for (double& v : clean_g) v *= unit;
        if (fine != 0) seen = clean;
        // 남은 것: 방향 θ, 센서 자리 s = t + R·o. ds = dt − [R·o]× dθ
        using namespace visual;
        const V3 arm = estimate.rotation * origin, turned = visual::log_so3(estimate.rotation * visual::t(prediction.rotation));
        const V3 moved = estimate.translation + arm - motion.position, pull = motion_prior->move * moved, twist = motion_prior->turn * turned, lever = visual::cross(arm, pull);
        const M3 across = -1.0 * hat(arm), mixed = motion_prior->move * across, both = visual::t(across) * mixed;
        for (int a = 0; a < 3; ++a) {
          clean_g[a] -= pull[a], clean_g[a + 3] -= twist[a] + lever[a];
          for (int b = 0; b < 3; ++b) {
            clean[a * 6 + b] += motion_prior->move[a * 3 + b], clean[a * 6 + b + 3] += mixed[a * 3 + b], clean[(b + 3) * 6 + a] += mixed[a * 3 + b];
            clean[(a + 3) * 6 + b + 3] += motion_prior->turn[a * 3 + b] + both[a * 3 + b];
          }
        }
        finite = finite && solve6(clean, clean_g, step);
        double norm = 0.0;
        for (double d : step) finite = finite && std::isfinite(d), norm += d * d;
        if (!finite) {
          total.count = -1;
          break;
        }
        move(estimate, step);
        if (std::sqrt(norm) < convergence) break;
        continue;
      }
      if (match.noise) {
        V6 gradient{}, step{};
        for (int a = 0; a < 6; ++a) gradient[a] = -total.jtr[a];
        // 정보 = JᵀWJ / kernel² 로 본다 (가중은 잔차가 kernel 쯤일 때를 1 로 잡았다)
        const double t = kAcceleration * frame_dt * frame_dt / match.kernel, r = kAngularAcceleration * frame_dt * frame_dt / match.kernel;
        if (!blend_step(total.jtj, total.noise, gradient, difference(estimate, prediction), free, {t, t, t, r, r, r}, step, follow)) {
          total.count = -1;
          break;
        }
        move(estimate, step);
        double norm = 0.0;
        for (double d : step) norm += d * d;
        if (std::sqrt(norm) < convergence) break;
        continue;
      }
      // 예측 쪽으로 약하게 당긴다 (prior): 벽 하나 · 복도처럼 안 보이는 방향은 예측이 남고, 잘 보이는 방향은 데이터가 이긴다
      const V3 turn = log_so3(mul(estimate.rotation, transpose(prediction.rotation)));
      const std::array<double, 6> away{estimate.translation[0] - prediction.translation[0], estimate.translation[1] - prediction.translation[1],
                                       estimate.translation[2] - prediction.translation[2], turn[0], turn[1], turn[2]};
      const double prior = kPrior * trace / 6.0 + 1e-12;
      for (int a = 0; a < 6; ++a) total.jtj[a * 6 + a] += prior, total.jtr[a] += prior * away[a];
      for (int a = 0; a < 6; ++a) {  // 묶은 자유도: 그 행 · 열을 단위로 → 고침 0
        if (free[a]) continue;
        for (int b = 0; b < 6; ++b) total.jtj[a * 6 + b] = total.jtj[b * 6 + a] = 0.0;
        total.jtj[a * 6 + a] = 1.0, total.jtr[a] = 0.0;
      }
      std::array<double, 6> b{}, delta{};
      for (int a = 0; a < 6; ++a) b[a] = -total.jtr[a];
      bool finite = solve6(total.jtj, b, delta);
      for (double d : delta) finite = finite && std::isfinite(d);
      if (!finite) {
        total.count = -1;
        break;
      }
      // 자기 자리 중심 회전 + 옮김
      estimate.rotation = mul(exp_so3({delta[3], delta[4], delta[5]}), estimate.rotation);
      for (int a = 0; a < 3; ++a) estimate.translation[a] += delta[a];
      double norm = 0.0;
      for (double d : delta) norm += d * d;
      if (std::sqrt(norm) < convergence) break;
    }
    return total;
  }

  // 공분산 = 헤시안 역 × 잔차² 를 고유 방향마다. 회전은 frame_range 를 팔로 곱해 m 단위로 맞춘 뒤 고유값을 견준다
  void update_covariance(bool success) {
    covariance.fill(0.0);
    degenerate = false;
    if (!success) {
      for (int i = 0; i < 6; ++i) covariance[i * 7] = kLostVariance;
      return;
    }
    if (resting) {
      for (int i = 0; i < 6; ++i) covariance[i * 7] = kVariance;
      return;
    }
    if (motion_prior) {  // 필터가 아는 만큼: 못 보는 방향은 못 본 동안 자란다. 자세의 점 t = s − R·o 로 옮긴다 (dt = ds + [R·o]× dθ)
      using namespace visual;
      const M3 turn = gyro.covariance(), across = hat(mul(pose.rotation, origin)), mixed = across * turn, place = motion.covariance() + mixed * visual::t(across);
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
          covariance[a * 6 + b] = place[a * 3 + b], covariance[a * 6 + b + 3] = covariance[(b + 3) * 6 + a] = mixed[a * 3 + b], covariance[(a + 3) * 6 + b + 3] = turn[a * 3 + b];
      degenerate = motion.widest() > kBlindSigma * kBlindSigma;
      for (int i = 0; i < 6; ++i) covariance[i * 7] = std::max(covariance[i * 7], kVariance);
      return;
    }
    const double arm = std::max(frame_range, 0.5);
    std::array<double, 36> h = hessian;
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b) h[a * 6 + b] = hessian[std::min(a, b) * 6 + std::max(a, b)] / ((a >= 3 ? arm : 1.0) * (b >= 3 ? arm : 1.0));
    std::array<double, 6> values{};
    std::array<double, 36> vectors{};
    jacobi_eigen6(h, values, vectors);
    const double top = *std::max_element(values.begin(), values.end());
    const double rms2 = std::max(hessian_rms2, kVariance * 1e-3);
    for (int k = 0; k < 6; ++k) {
      double variance = values[k] > 0.0 ? rms2 / values[k] : kLostVariance;
      if (!(values[k] > kDegenerateRatio * top)) variance = kLostVariance, degenerate = true;
      for (int a = 0; a < 6; ++a)
        for (int b = 0; b < 6; ++b)
          covariance[a * 6 + b] += variance * vectors[a * 6 + k] * vectors[b * 6 + k] * (a >= 3 ? 1.0 / arm : 1.0) * (b >= 3 ? 1.0 / arm : 1.0);
    }
    for (int i = 0; i < 6; ++i) covariance[i * 7] = std::max(covariance[i * 7], kVariance);
  }

  // 굵은 지도에서 이 자세가 얼마나 잘 맞나: 문턱 안에 짝이 있는 점 수 (잔차만큼 깎는다)
  double score(const std::vector<V3>& source, const Pose& pose_guess, double gate) {
    const Match match{gate, gate, 1, 0.0, origin};
    const unsigned chunks = pool.size();
    std::vector<Accumulator> parts(chunks);
    pool.run([&](unsigned c) {
      const auto [begin, end] = chunk(source.size(), c, chunks);
      parts[c] = accumulate(coarse_map, kCoarseScale * options.voxel_size, source, pose_guess, begin, end, match);
    });
    double total = 0.0;
    for (const Accumulator& part : parts) total += part.count - part.residual2 / (gate * gate);
    return total;
  }

  // 빨리 돌기 시작하면 (프레임당 10° 넘게) 일정 속도 예측이 멀어 가까운 짝으로는 못 끌어온다 → 제자리 yaw 를 몇 개 시험해 가장 잘 맞는 데서 시작
  Pose search_yaw(const std::vector<V3>& source, const Pose& prediction) {
    const double gate = kCoarseScale * options.voxel_size;
    Pose best = prediction;
    double best_score = score(source, prediction, gate);
    for (int k = -kYawSteps; k <= kYawSteps; ++k) {
      if (k == 0) continue;
      Pose candidate = prediction;
      candidate.rotation = mul(exp_so3({0.0, 0.0, k * kYawStep}), prediction.rotation);
      const double s = score(source, candidate, gate);
      if (s > best_score * kYawMargin) best_score = s, best = candidate;
    }
    return best;
  }

  // LeGO-LOAM 1 단계: 바닥 점으로 z · roll · pitch 만, 거칠게 → 곱게. 맞추면 start 를 고치고 true (바닥이 모자라면 false, start 그대로)
  bool ground_step(const std::vector<V3>& ground, const std::vector<V3>& coarse_ground, const Pose& initial, Pose& start) {
    if (static_cast<int>(ground.size()) < kMinGround) return false;
    const double s = sigma(), loose = std::max(s, kInitialSigma);
    Pose g = start;
    if (gauss_newton(coarse_map, kCoarseScale * options.voxel_size, coarse_ground, initial, g, loose, 1, 10.0 * options.convergence, 0, kGroundDof, true).count <
        kMinCorrespondences / 4) {
      g = start;
    }
    if (gauss_newton(map, options.voxel_size, ground, initial, g, s, 1, options.convergence, 1, kGroundDof, true).count < kMinGround) return false;
    start = g;
    return true;
  }

  // 반환: 맞춘 자세, 성공 여부.
  // ground: LeGO-LOAM 두 단계 (바닥 점 → z · roll · pitch, 나머지 → x · y · yaw). 이때 source · coarse_source 는 바닥을 뺀 나머지.
  // 바닥이 모자라면 1 단계를 건너뛰어 z · roll · pitch 는 예측 그대로
  struct Shades {  // 점 목록마다 밝기
    std::vector<float> source, ground, coarse, coarse_ground;
  };
  // 색 짝은 바닥 점도 쓴다 (바닥 무늬가 x · y · yaw 를 잡는다): 점대면 점 뒤에 이어 붙인다
  static std::vector<V3> join(const std::vector<V3>& points, const std::vector<float>& shade, const std::vector<V3>* more, const std::vector<float>& more_shade,
                              std::vector<float>& out) {
    std::vector<V3> all = points;
    out = shade;
    if (more != nullptr) all.insert(all.end(), more->begin(), more->end()), out.insert(out.end(), more_shade.begin(), more_shade.end());
    return all;
  }
  std::pair<Pose, bool> register_frame(const std::vector<V3>& source, const std::vector<V3>& coarse_source, const Pose& initial,
                                       const std::vector<V3>* ground = nullptr, const std::vector<V3>* coarse_ground = nullptr,
                                       const Shades* shades = nullptr) {
    const double s = sigma(), loose = std::max(s, kInitialSigma);
    // 빨리 돌 때 바닥 점이 엉뚱한 수평면 (상자 윗면) 에 붙지 않게 yaw 시험을 먼저 한다 (yaw 만 바꾼다)
    Pose start = ground != nullptr && options.motion_model != IcpOdometry::MotionModel::wheel ? search_yaw(coarse_source, initial) : initial;
    ground_used = ground != nullptr && ground_step(*ground, *coarse_ground, initial, start);
    const int hessian_mode = ground_used ? 2 : 1;
    if (options.motion_model == IcpOdometry::MotionModel::wheel) {  // 바퀴 예측에서 시작 (yaw 시험 없이): 굵게 → 곱게, (d, θ) 만
      Pose estimate = start;
      if (gauss_newton(coarse_map, kCoarseScale * options.voxel_size, coarse_source, start, estimate, loose, 1, 10.0 * options.convergence, 0, kAllDof, false, true)
              .count < kMinCorrespondences / 4) {
        estimate = start;
      }
      const Accumulator total = gauss_newton(map, options.voxel_size, source, start, estimate, s, 1, options.convergence, hessian_mode, kAllDof, false, true);
      correspondences = std::max(0, total.count + total.point_count);
      if (total.count < 0 || correspondences < kMinCorrespondences) return {start, false};
      if (total.count > 0 && std::sqrt(total.residual2 / total.count) > s) return {start, false};
      return {estimate, true};
    }
    // 바닥이 안 보인 장: hold_tilt 면 LeGO-LOAM 처럼 z · roll · pitch 를 앞 값으로 두고, 아니면 2 단계가 6 자유도를 다 푼다 (벽 · 모서리로 —
    // 손에 든 카메라는 바닥이 안 보이는 동안에도 기울기가 바뀐다)
    const std::array<bool, 6>& free = ground_used || (ground != nullptr && options.hold_tilt) ? kPlanarDof : kAllDof;
    Pose estimate = ground != nullptr || motion_prior ? start : search_yaw(coarse_source, start);
    const Pose searched = estimate;
    // 거칠게 먼저: 예측이 크게 틀린 때 (갑자기 돌기 시작 · 빨리 돈다) 를 끌어온 뒤 적응 문턱으로 다듬는다.
    //   1) 굵은 지도 (복셀 ×4, 이웃 ±1 칸 = 수십 cm) 2) 고운 지도 이웃 ±2 칸 (넷에 하나만 — 125 칸이라 비싸다) 3) 고운 지도 ±1 칸
    std::vector<float> shade;
    const std::vector<V3> coarse_all = shades != nullptr ? join(coarse_source, shades->coarse, coarse_ground, shades->coarse_ground, shade) : coarse_source;
    if (gauss_newton(coarse_map, kCoarseScale * options.voxel_size, coarse_all, start, estimate, loose, 1, 10.0 * options.convergence, 0, free, false, false,
                     shades != nullptr ? &shade : nullptr, coarse_source.size())
            .count < kMinCorrespondences / 4) {
      estimate = searched;
    }
    std::vector<V3> sparse;
    for (std::size_t i = 0; i < source.size(); i += 4) sparse.push_back(source[i]);
    const Pose before = estimate;
    if (gauss_newton(map, options.voxel_size, sparse, start, estimate, loose, 2, 10.0 * options.convergence, 0, free).count < kMinCorrespondences / 4) estimate = before;
    const std::vector<V3> all = shades != nullptr ? join(source, shades->source, ground, shades->ground, shade) : source;
    const Accumulator total = gauss_newton(map, options.voxel_size, all, start, estimate, s, 1, options.convergence, hessian_mode, free, false, false,
                                           shades != nullptr ? &shade : nullptr, source.size());
    correspondences = std::max(0, total.count + total.point_count);
    if (total.count < 0 || correspondences < kMinCorrespondences) return {initial, false};
    if (total.count > 0 && std::sqrt(total.residual2 / total.count) > s) return {initial, false};  // 평균 잔차가 예상 모델 오차보다 크다
    return {estimate, true};
  }

  // odom 좌표 점을 지도에 넣고 (칸이 차면 더 흔들리는 점을 더 정확한 점으로 바꾼다), 멀어진 복셀을 지우고, 이번에 바뀐 칸의 법선을 다시 구한다
  // changed: 바뀐 칸 key (넣은 · 지운 칸) — GPU 거울용, nullptr 이면 안 모은다
  void update_map(VoxelMap& map, double voxel_size, const std::vector<V3>& frame, std::size_t& map_points, std::vector<std::uint64_t>* changed = nullptr,
                  const std::vector<float>* shade = nullptr) {
    const double inverse_size = 1.0 / voxel_size;
    std::unordered_set<std::uint64_t> touched;
    for (std::size_t i = 0; i < frame.size(); ++i) {
      const V3& local = frame[i];
      const V3 r = mul(pose.rotation, local);
      const V3 p{r[0] + pose.translation[0], r[1] + pose.translation[1], r[2] + pose.translation[2]};
      const auto v = voxel_of(p, inverse_size);
      const std::uint64_t key = voxel_key(v[0], v[1], v[2]);
      const V3 ray{local[0] - origin[0], local[1] - origin[1], local[2] - origin[2]};
      const MapPoint point{{static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])},
                           static_cast<float>(std::max(kSigmaFloor, options.depth_noise * dot(ray, ray))),
                           shade != nullptr ? (*shade)[i] : std::numeric_limits<float>::quiet_NaN()};
      auto& cell = map[key].points;
      if (cell.size() < kPointsPerVoxel) {
        cell.push_back(point);
        ++map_points;
      } else {
        auto worst = std::max_element(cell.begin(), cell.end(), [](const MapPoint& a, const MapPoint& b) { return a.sigma < b.sigma; });
        if (worst->sigma <= point.sigma) continue;
        *worst = point;
      }
      touched.insert(key);
    }
    // 먼 칸 버리기는 지도 전체를 훑는다 (칸 2.5 cm 면 수십만 칸, 100 ms 넘게): 그만큼 움직였을 때만
    V3& swept = &map == &coarse_map ? coarse_swept : map_swept;
    const V3 moved{pose.translation[0] - swept[0], pose.translation[1] - swept[1], pose.translation[2] - swept[2]};
    const bool sweep = !(dot(moved, moved) < kSweepDistance * kSweepDistance);  // 처음 (NaN) 도
    if (sweep) swept = {pose.translation[0], pose.translation[1], pose.translation[2]};
    const double radius2 = options.local_map_radius * options.local_map_radius;
    if (sweep) {
      std::vector<std::vector<std::uint64_t>> far(pool.size());
      pool.run([&](unsigned c) {
        const auto [begin, end] = chunk(map.slots(), c, pool.size());
        for (std::size_t h = begin; h < end; ++h) {
          const auto [key, voxel] = map.slot(h);
          if (voxel == nullptr) continue;
          const auto& q = voxel->points.front().point;
          const double dx = q[0] - pose.translation[0], dy = q[1] - pose.translation[1], dz = q[2] - pose.translation[2];
          if (dx * dx + dy * dy + dz * dz > radius2) far[c].push_back(key);
        }
      });
      for (const auto& keys : far)
        for (const std::uint64_t key : keys) {
          map_points -= map.at(key)->points.size();
          touched.erase(key);
          if (changed != nullptr) changed->push_back(key);
          map.erase(key);
        }
    }
    std::vector<std::pair<std::uint64_t, Voxel*>> pending;
    pending.reserve(touched.size());
    for (const std::uint64_t key : touched) pending.emplace_back(key, &map[key]);
    if (changed != nullptr) changed->insert(changed->end(), touched.begin(), touched.end());
    const unsigned chunks = pool.size();
    pool.run([&](unsigned c) {  // 지도 구조는 안 바꾸고 각자 맡은 칸의 법선만 쓴다
      const auto [begin, end] = chunk(pending.size(), c, chunks);
      for (std::size_t i = begin; i < end; ++i) {
        Voxel& voxel = *pending[i].second;
        const auto& q = voxel.points.front().point;
        const V3 center{q[0], q[1], q[2]};  // 수치 안정: 이 점 기준
        const auto v = voxel_of(center, inverse_size);
        double weight = 0.0, weight2 = 0.0;
        int count = 0, lit = 0;
        double light = 0.0, lit_weight = 0.0, lit_weight2 = 0.0;  // 밝기는 색 있는 점끼리만: 새 곳은 늘 화각 가장자리 (색 없는 점) 로 먼저 들어온다
        V3 sum{}, slope{}, lit_sum{};
        M3 outer{}, lit_outer{};
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz) {
              const Voxel* cell = map.at(voxel_key(v[0] + dx, v[1] + dy, v[2] + dz));
              if (cell == nullptr) continue;
              for (const MapPoint& o : cell->points) {
                const V3 d{o.point[0] - center[0], o.point[1] - center[1], o.point[2] - center[2]};
                const double w = 1.0 / (static_cast<double>(o.sigma) * o.sigma);  // 가까이서 본 점이 법선을 정한다
                weight += w, weight2 += w * w;
                ++count;
                for (int a = 0; a < 3; ++a) {
                  sum[a] += w * d[a];
                  for (int b = 0; b < 3; ++b) outer[a * 3 + b] += w * d[a] * d[b];
                }
                if (!std::isfinite(o.shade)) continue;
                ++lit, lit_weight += w, lit_weight2 += w * w, light += w * o.shade;
                for (int a = 0; a < 3; ++a) {
                  lit_sum[a] += w * d[a], slope[a] += w * d[a] * o.shade;
                  for (int b = 0; b < 3; ++b) lit_outer[a * 3 + b] += w * d[a] * d[b];
                }
              }
            }
        voxel.has_normal = count >= kMinNormalPoints;
        if (!voxel.has_normal) continue;
        M3 covariance{};
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) covariance[a * 3 + b] = outer[a * 3 + b] / weight - sum[a] * sum[b] / (weight * weight);
        const V3 normal = smallest_eigenvector(covariance);
        const double trace = covariance[0] + covariance[4] + covariance[8];
        {  // 법선 분산 (Hatleskog & Alexis 2024 식 34): 면에서 벗어난 분산 λ₃ / (점 수 × 면 안에서 좁은 쪽 퍼짐 λ₂)
          const double l3 = std::max(0.0, dot(normal, mul(covariance, normal))), sum12 = trace - l3;
          const double minors = covariance[0] * covariance[4] - covariance[1] * covariance[3] + covariance[0] * covariance[8] - covariance[2] * covariance[6] +
                                covariance[4] * covariance[8] - covariance[5] * covariance[7];
          const double l12 = minors - l3 * sum12, l2 = 0.5 * (sum12 - std::sqrt(std::max(0.0, sum12 * sum12 - 4.0 * l12)));
          const double freedom = std::max(1.0, weight * weight / weight2 - 3.0);
          voxel.normal_variance = static_cast<float>(l2 > 0.0 ? std::min(1.0, l3 / (freedom * l2)) : 1.0);
          voxel.gradient = {}, voxel.gradient_variance = 0.0F;
          if (shade != nullptr && lit >= kMinNormalPoints && l2 > 0.0) {  // 밝기 = c + d·(p − q), d 는 면 안
            const V3 e1 = tangent(normal), e2 = cross(normal, e1);
            V3 mixed{};
            M3 spread{};
            for (int a = 0; a < 3; ++a) {
              mixed[a] = slope[a] / lit_weight - lit_sum[a] * light / (lit_weight * lit_weight);
              for (int b = 0; b < 3; ++b) spread[a * 3 + b] = lit_outer[a * 3 + b] / lit_weight - lit_sum[a] * lit_sum[b] / (lit_weight * lit_weight);
            }
            const V3 c1 = mul(spread, e1), c2 = mul(spread, e2);
            const double a11 = dot(e1, c1), a12 = dot(e1, c2), a22 = dot(e2, c2), b1 = dot(e1, mixed), b2 = dot(e2, mixed), det = a11 * a22 - a12 * a12;
            if (det > 1e-12 * a11 * a22) {
              const double x1 = (a22 * b1 - a12 * b2) / det, x2 = (a11 * b2 - a12 * b1) / det;
              for (int a = 0; a < 3; ++a) voxel.gradient[a] = static_cast<float>(x1 * e1[a] + x2 * e2[a]);
              voxel.light = static_cast<float>(light / lit_weight);
              for (int a = 0; a < 3; ++a) voxel.middle[a] = static_cast<float>(center[a] + lit_sum[a] / lit_weight);
              const double narrow = lit == count ? l2 : 0.5 * (a11 + a22 - std::sqrt((a11 - a22) * (a11 - a22) + 4.0 * a12 * a12));  // 색 있는 점의 좁은 쪽 퍼짐
              voxel.gradient_variance = static_cast<float>(options.color_noise * options.color_noise / (std::max(1.0, lit_weight * lit_weight / lit_weight2 - 3.0) * narrow));
            }
          }
        }
        voxel.planarity = static_cast<float>(trace > 0.0 ? dot(normal, mul(covariance, normal)) / trace : 1.0);
        voxel.normal = {static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2])};
      }
    });
  }
};

IcpOdometry::IcpOdometry(Options options) : impl_(std::make_unique<Impl>(options)) {
  impl_->gyro.noise.gyro = options.gyro_noise_density, impl_->gyro.noise.gyro_walk = options.gyro_random_walk, impl_->gyro.start_bias(options.gyro_bias_sigma);
}
void IcpOdometry::set_imu_mount(const Pose& base_from_imu) { impl_->gyro.mount = base_from_imu.rotation, impl_->gyro.mounted = true; }
void IcpOdometry::add_imu(double stamp, const std::array<double, 3>& gyro, const std::array<double, 3>& accel) {
  auto& samples = impl_->gyro.samples;
  if (!samples.empty() && stamp < samples.back().time - 0.5) samples.clear();  // 시계가 새로 맞춰졌다 (폰을 다시 꽂음)
  if (!samples.empty() && !(stamp > samples.back().time)) return;
  samples.push_back({stamp, gyro, accel});
  if (samples.size() > 20000) samples.pop_front();  // 붙은 각도를 알 때까지 (100 초 · 200 Hz)
}
bool IcpOdometry::imu_covers(double stamp) const { return !impl_->gyro.samples.empty() && impl_->gyro.samples.back().time >= stamp + impl_->gyro.late; }
IcpOdometry::GyroState IcpOdometry::gyro() const { return {impl_->gyro.bias, impl_->gyro.mount, impl_->gyro.late, impl_->motion_prior.has_value(), impl_->still, std::max({impl_->gyro.sigma(3), impl_->gyro.sigma(4), impl_->gyro.sigma(5)}), impl_->resting}; }
IcpOdometry::~IcpOdometry() = default;
const IcpOdometry::Pose& IcpOdometry::pose() const { return impl_->output; }
const IcpOdometry::Pose* IcpOdometry::leveled() const { return impl_->just_leveled ? &impl_->level : nullptr; }
const std::string& IcpOdometry::device() const { return impl_->device_text; }
const std::array<double, 6>& IcpOdometry::velocity() const { return impl_->velocity; }
std::size_t IcpOdometry::map_size() const { return impl_->map_points; }
int IcpOdometry::correspondences() const { return impl_->correspondences; }
const std::array<double, 36>& IcpOdometry::covariance() const { return impl_->covariance; }
bool IcpOdometry::degenerate() const { return impl_->degenerate; }

bool IcpOdometry::add_frame(const std::vector<std::array<float, 3>>& points, const Pose& base_from_sensor, double stamp, const Pose* wheel_motion,
                            const std::vector<float>* times, const std::vector<std::array<std::uint8_t, 3>>* colors) {
  Impl& s = *impl_;
  s.just_leveled = false;
  const double dt = stamp - s.stamp;
  if (s.started && !(dt > 0.0)) return false;
  if (s.started && s.options.motion_model == MotionModel::wheel && wheel_motion == nullptr) return false;  // 바퀴 모드는 바퀴 odom 이 있어야 한다
  // 연속 시간 (CT-ICP): 점마다 시각이 있을 때만. 시선 평균 (깊이 카메라용) 은 시각을 섞으니 건너뛰고 거리만 자른다
  const bool timed = s.options.continuous_time && times != nullptr && times->size() == points.size();
  const bool colored = s.options.color_noise > 0.0 && !timed && colors != nullptr && colors->size() == points.size();
  std::vector<float> raw_shade, clipped_shade, ground_shade;  // 점마다 밝기 (0 – 1), 점 목록과 같은 차례
  if (colored) {
    raw_shade.reserve(points.size());
    for (const auto& c : *colors) {  // rgb 0 = 색이 없는 점 (색 화각 밖: realsense allow_no_texture_points) — 검정으로 읽으면 화각 가장자리가 무늬가 된다
      const int sum = c[0] + c[1] + c[2];
      raw_shade.push_back(sum > 0 ? static_cast<float>(sum) / 765.0F : std::numeric_limits<float>::quiet_NaN());
    }
  }
  std::vector<V3> clipped;
  std::vector<double> clipped_times;
  if (timed) {
    const double min2 = s.options.min_range * s.options.min_range, max2 = s.options.max_range * s.options.max_range;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const V3 p{points[i][0], points[i][1], points[i][2]};
      const double d2 = dot(p, p);
      if (!std::isfinite(d2) || d2 < min2 || d2 > max2 || !std::isfinite((*times)[i])) continue;
      const V3 q = mul(base_from_sensor.rotation, p);
      clipped.push_back({q[0] + base_from_sensor.translation[0], q[1] + base_from_sensor.translation[1], q[2] + base_from_sensor.translation[2]});
      clipped_times.push_back((*times)[i]);
    }
  } else {
    const std::vector<V3> filtered = colored ? filter_depth(points, s.options, s.pool, &raw_shade, &clipped_shade) : filter_depth(points, s.options, s.pool);
    clipped.reserve(filtered.size());
    for (const V3& p : filtered) {
      const V3 q = mul(base_from_sensor.rotation, p);
      clipped.push_back({q[0] + base_from_sensor.translation[0], q[1] + base_from_sensor.translation[1], q[2] + base_from_sensor.translation[2]});
    }
  }
  s.origin = base_from_sensor.translation;
  if (s.options.photometric && colored) s.draw(points, raw_shade, base_from_sensor);
  std::vector<V3> ground_points;
  if (s.options.ground_segmentation && !timed) {  // 바닥 (LeGO-LOAM) 은 따로: 지금 예측한 중력으로 세워 나눈다
    const Pose guess = !s.started ? s.pose : wheel_motion != nullptr ? compose(s.pose, *wheel_motion) : s.predict(dt);
    const std::vector<bool> mask = segment_ground(clipped, guess.rotation, s.origin, s.options.depth_filter_angle > 0.0 ? s.options.depth_filter_angle : kGroundGrid);
    std::vector<V3> rest;
    rest.reserve(clipped.size());
    std::vector<float> rest_shade;
    for (std::size_t i = 0; i < clipped.size(); ++i) {
      (mask[i] ? ground_points : rest).push_back(clipped[i]);
      if (colored) (mask[i] ? ground_shade : rest_shade).push_back(clipped_shade[i]);
    }
    clipped.swap(rest), clipped_shade.swap(rest_shade);
  }
  std::vector<float> frame_shade, ground_frame_shade;
  const std::vector<V3> ground_frame = downsample(ground_points, 0.5 * s.options.voxel_size, &ground_shade, colored ? &ground_frame_shade : nullptr);
  std::vector<V3> frame;
  std::vector<double> frame_times;
  if (timed) {
    downsample_timed(clipped, clipped_times, 0.5 * s.options.voxel_size, frame, frame_times);
  } else {
    frame = downsample(clipped, 0.5 * s.options.voxel_size, &clipped_shade, colored ? &frame_shade : nullptr);
  }
  double duration = 0.0;  // 장 길이 (s): 가장 늦은 점
  for (double t : frame_times) duration = std::max(duration, t);
  double frame_range = 0.0;  // 점들의 평균 거리: 회전 오차가 점을 이만큼의 팔로 옮긴다
  for (const V3& p : frame) frame_range += std::sqrt(dot(V3{p[0] - s.origin[0], p[1] - s.origin[1], p[2] - s.origin[2]}, V3{p[0] - s.origin[0], p[1] - s.origin[1], p[2] - s.origin[2]}));
  frame_range /= std::max<std::size_t>(1, frame.size());
  s.frame_range = frame_range;
  bool ok = true;
  if (s.started) {
    if (dt > 1.0) {  // 오래 끊겼다: 옛 속도로 멀리 내다보지 않고, 옛 그림에 맞추지 않는다
      s.velocity = {};
      for (auto& key : s.keys) key.clear();
      s.seen_depths.clear();
    }
    // Kinematic-ICP: 첫 추정 = 지난 자세 · 바퀴 상대 이동
    Pose prediction = s.options.motion_model == MotionModel::wheel ? compose(s.pose, *wheel_motion) : s.predict(dt);
    s.motion_prior.reset();
    bool heard = false;  // 이 장에 자이로가 있다
    if (s.options.imu_fusion) {
      if (s.gyro.mounted) s.catch_up();
      heard = s.gyro.advance(s.stamp, stamp);
      const double follow = dt / (dt + kStillTime);
      for (int a = 0; a < 3; ++a) s.slow_velocity[a] += follow * (s.motion.velocity[a] - s.slow_velocity[a]);
      if (dt > 1.0) s.motion.start(s.sensor());  // 오래 끊겼다: 속도를 모른다
      s.motion.advance(dt);
      s.resting = s.options.zero_velocity_update && s.gyro.resting(stamp);
      s.still = heard && s.gyro.turning < kStillTurn && s.gyro.fastest < 4.0 * kStillTurn && dot(s.slow_velocity, s.slow_velocity) < kStillSpeed * kStillSpeed;
      if (s.resting) {
        s.still = true, prediction = s.pose;
      } else if (heard && !s.still && s.gyro.known()) {
        prediction.rotation = s.gyro.attitude;
        const V3 arm = mul(prediction.rotation, s.origin);  // 속도는 센서 자리에서 잇는다: base 는 카메라 아래라 고개만 돌려도 옆으로 간다
        for (int a = 0; a < 3; ++a) prediction.translation[a] = s.motion.position[a] - arm[a];
        s.motion_prior = {s.gyro.information(), s.motion.information()};
      }
    }
    if (s.options.reject_free_space_points) {
      std::vector<char> gone(frame.size(), 0);
      const unsigned chunks = s.pool.size();
      s.pool.run([&](unsigned c) {
        const auto [first, last] = chunk(frame.size(), c, chunks);
        for (std::size_t i = first; i < last; ++i) gone[i] = s.was_free(frame[i], prediction) ? 1 : 0;
      });
      if (2 * static_cast<std::size_t>(std::count(gone.begin(), gone.end(), 1)) < frame.size()) {  // 절반이 넘으면 들어온 것이 아니라 예측이 틀린 것이다
        std::size_t kept = 0;
        for (std::size_t i = 0; i < frame.size(); ++i) {
          if (gone[i] != 0) continue;
          frame[kept] = frame[i];
          if (colored) frame_shade[kept] = frame_shade[i];
          ++kept;
        }
        frame.resize(kept);
        if (colored) frame_shade.resize(kept);
      }
    }
    Impl::Shades shades;
    std::vector<V3> source = downsample(frame, 1.5 * s.options.voxel_size, &frame_shade, colored ? &shades.source : nullptr);
    s.source_normals.clear();
    if (s.options.max_normal_angle > 0.0 || s.options.reject_depth_edges) {
      Surroundings seen = surroundings(frame, source, s.origin, s.options.voxel_size, s.pool);
      if (s.options.reject_depth_edges) {
        std::size_t kept = 0;
        for (std::size_t i = 0; i < source.size(); ++i) {
          if (seen.edge[i] != 0) continue;
          source[kept] = source[i], seen.normals[kept] = seen.normals[i];
          if (colored) shades.source[kept] = shades.source[i];
          ++kept;
        }
        source.resize(kept), seen.normals.resize(kept);
        if (colored) shades.source.resize(kept);
      }
      if (s.options.max_normal_angle > 0.0) s.source_normals = std::move(seen.normals);
    }
    const std::vector<V3> coarse_source = downsample(frame, kCoarseScale * s.options.voxel_size, &frame_shade, colored ? &shades.coarse : nullptr);
    const std::vector<V3> ground_source = downsample(ground_frame, 1.5 * s.options.voxel_size, &ground_frame_shade, colored ? &shades.ground : nullptr);
    const std::vector<V3> coarse_ground = downsample(ground_frame, kCoarseScale * s.options.voxel_size, &ground_frame_shade, colored ? &shades.coarse_ground : nullptr);
    // 연속 시간이면 바닥 (1 단계) 은 CT 뒤 왜곡 푼 점으로 (아래)
    s.frame_dt = dt;
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b) s.follow[a * 6 + b] = a == b ? 1.0 : 0.0;
    if (s.options.level_to_planes) s.faces = Impl::find_faces(source, s.origin);
    auto [estimate, success] = s.resting ? std::pair{s.pose, true} :  // 멈췄다: 움직인 것은 장면이다
        s.register_frame(source, coarse_source, prediction, s.options.ground_segmentation && !timed ? &ground_source : nullptr, &coarse_ground, colored ? &shades : nullptr);
    // 바닥을 본 장은 z · roll · pitch 가 바닥 단계로 잡혀 x 가 엉키지 않는다. 그때까지 줄이면 걷는 중 약한 장마다 앞으로 덜 간다 (손 몸 1 대 녹화에서 잼)
    // 연속 시간: 끝 = 시작 · 속도 × 장 길이 로 시작해 둘을 같이 푼다
    s.end_pose = estimate;
    if (timed && duration > 0.0) {
      const Pose spread{exp_so3({s.velocity[3] * duration, s.velocity[4] * duration, s.velocity[5] * duration}),
                        {s.velocity[0] * duration, s.velocity[1] * duration, s.velocity[2] * duration}};
      s.end_pose = compose(estimate, spread);
      if (success) {
        std::vector<V3> timed_source;
        std::vector<double> timed_alpha;
        downsample_timed(frame, frame_times, 1.5 * s.options.voxel_size, timed_source, timed_alpha);
        for (double& a : timed_alpha) a = std::clamp(a / duration, 0.0, 1.0);
        // 장 사이가 비면 (밀려서 버린 장) 지난 끝 자세를 그 틈만큼 속도로 옮겨 이어짐의 기준으로 쓴다
        const double gap = std::max(0.0, dt - s.previous_duration);
        s.previous_end = compose(s.previous_end, Pose{exp_so3({s.velocity[3] * gap, s.velocity[4] * gap, s.velocity[5] * gap}),
                                                     {s.velocity[0] * gap, s.velocity[1] * gap, s.velocity[2] * gap}});
        s.previous_begin = compose(s.previous_begin, Pose{exp_so3({s.velocity[3] * gap, s.velocity[4] * gap, s.velocity[5] * gap}),
                                                         {s.velocity[0] * gap, s.velocity[1] * gap, s.velocity[2] * gap}});
        Pose begin = estimate, end = s.end_pose;
        const CtAccumulator total = s.gauss_newton_ct(timed_source, timed_alpha, begin, end, s.sigma());
            if (total.count >= kMinCorrespondences && std::sqrt(total.residual2 / total.count) <= s.sigma()) {
          estimate = begin, s.end_pose = end;
          s.correspondences = total.count;
        }
        // LeGO-LOAM 1 단계를 CT 뒤에: 바닥은 왜곡을 푼 점에서 고르고, z · roll · pitch 보정 D 를 시작 · 끝에 똑같이 (D·T_begin, D·T_end —
        // 둘 사이 상대 움직임 (= 왜곡 풀기) 은 그대로). 2 단계 (x · y · yaw 와 장 안 움직임) 는 위 CT 그대로
        if (s.options.ground_segmentation) {
          // 줄 이웃을 보므로 솎기 전 점으로 (솎은 점은 고도 칸이 비어 바닥이 거의 안 잡힌다)
          const std::vector<V3> straight = deskew(clipped, clipped_times, duration, estimate, s.end_pose);
          const std::vector<V3> ground = downsample(ground_of(straight, estimate.rotation, s.origin, s.options), 0.5 * s.options.voxel_size);
          Pose g = estimate;
          s.ground_used = s.ground_step(downsample(ground, 1.5 * s.options.voxel_size), downsample(ground, kCoarseScale * s.options.voxel_size), prediction, g);
          if (s.ground_used) {
            const Pose correction = compose(g, inverse(estimate));
            estimate = g, s.end_pose = compose(correction, s.end_pose);
          }
        }
      }
    }
    ok = success;
    if (success) {  // 예측과 어긋난 정도로 문턱을 고친다 (KISS-ICP)
      const Pose deviation = compose(inverse(prediction), estimate);
      const V3 w = log_so3(deviation.rotation);
      const double error = std::sqrt(dot(deviation.translation, deviation.translation)) +
                           2.0 * frame_range * std::sin(std::sqrt(dot(w, w)) / 2.0);
      if (error > kMinMotion) s.model_sse += error * error, ++s.model_samples;
    }
    Pose tracked = estimate;  // 속도를 재는 자세
    if (success && s.options.solution_remapping) {
      const V6 d = difference(estimate, prediction);
      V6 kept{};
      for (int a = 0; a < 6; ++a)
        for (int b = 0; b < 6; ++b) kept[a] += s.follow[a * 6 + b] * d[b];
      tracked = prediction;
      move(tracked, kept);
    }
    const Pose increment = compose(inverse(s.pose), tracked);
    const V3 w = log_so3(increment.rotation);
    s.velocity = {increment.translation[0] / dt, increment.translation[1] / dt, increment.translation[2] / dt, w[0] / dt, w[1] / dt, w[2] / dt};
    if (!success) for (double& v : s.velocity) v *= kLostDecay;  // 못 맞춘 동안 옛 속도로 끝없이 돌지 않게 (손에 든 카메라는 멈춰 서기 쉽다)
    if (s.options.ground_segmentation && !s.ground_used && s.options.hold_tilt) s.velocity[2] = s.velocity[3] = s.velocity[4] = 0.0;  // 바닥이 안 보였다: z · roll · pitch 는 앞 값 그대로 (LeGO-LOAM)
    s.pose = estimate;
    s.pose.rotation = to_rotation(to_quaternion(s.pose.rotation));  // 회전이 조금씩 비뚤어지는 것을 바로잡는다
    if (s.options.imu_fusion) {
      if (s.motion_prior && success) {
        // ICP 가 혼자 아는 것: 방향은 이동을 소거하고, 자리는 방향 (자이로까지 넣은 것) 을 소거한 정규방정식 (슈어). (센서 자리, 방향) 으로 바꿔서: dt = ds + [R·o]× dθ
        using namespace visual;
        M3 ss{}, st{}, tt{};
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) ss[a * 3 + b] = s.seen[a * 6 + b], st[a * 3 + b] = s.seen[a * 6 + b + 3], tt[a * 3 + b] = s.seen[(a + 3) * 6 + b + 3];
        const M3 across = hat(mul(s.pose.rotation, s.origin));
        tt = tt + visual::t(across) * (ss * across) + visual::t(across) * st + visual::t(st) * across, st = st + ss * across;
        const M3 turn = tt + (-1.0) * (visual::t(st) * (GyroFilter::inverse3(ss + 1e-3 * kIdentity) * st));
        const M3 place = ss + (-1.0) * (st * (GyroFilter::inverse3(tt + s.motion_prior->turn) * visual::t(st)));
        s.gyro.settle(s.pose.rotation, turn);
        s.motion.settle(s.sensor(), place);
      } else {
        if (s.resting) s.motion.start(s.sensor());  // 속도 0 에서, 다시 움직이면 얼마든지 빠를 수 있다
        else if (success) s.motion.measure(s.sensor(), kPlainSigma);
        else s.motion.place(s.sensor());
        if (heard && success) s.gyro.measure(s.pose.rotation, dt, s.still);
        else if (!heard) s.gyro.attitude = s.pose.rotation;
        if (!s.gyro.mounted && success && s.past.size() < 4000) s.past.push_back({stamp, s.pose.rotation, dot(s.slow_velocity, s.slow_velocity)});
      }
    }
  } else {
    s.end_pose = s.pose;
    s.motion.start(s.sensor());
  }
  if (s.options.photometric && colored) {
    const Pose since = compose(inverse(s.key_pose), s.pose);
    const V3 w = log_so3(since.rotation);
    const V3 a = mul(s.key_pose.rotation, s.origin), b = mul(s.pose.rotation, s.origin);
    const V3 moved{s.pose.translation[0] + b[0] - s.key_pose.translation[0] - a[0], s.pose.translation[1] + b[1] - s.key_pose.translation[1] - a[1],
                   s.pose.translation[2] + b[2] - s.key_pose.translation[2] - a[2]};
    if (!s.started || !ok || s.keys[1].empty() || dot(moved, moved) > kKeyMove * kKeyMove || dot(w, w) > kKeyTurn * kKeyTurn) s.take_key(clipped);
  }
  if (s.options.level_to_floor && s.started && ok && !(s.resting && s.leveled)) s.update_level(downsample(frame, 1.5 * s.options.voxel_size), stamp);
  s.output = s.options.level_to_floor ? compose(s.level, s.pose) : s.pose;
  if (timed && duration > 0.0) frame = deskew(frame, frame_times, duration, s.pose, s.end_pose);  // 지도에는 왜곡을 푼 점
  s.previous_begin = s.pose, s.previous_end = s.end_pose, s.previous_duration = duration;
  if (s.started) {
    s.update_covariance(ok);
  } else {  // 첫 장이 원점이다
    const std::vector<V3> floor = timed && s.options.ground_segmentation ? ground_of(clipped, s.pose.rotation, s.origin, s.options) : ground_frame;  // 첫 장: 왜곡 없음 (시작 = 끝)
    if (s.options.flat_floor && !floor.empty()) {
      std::vector<double> z;
      for (const V3& p : floor) z.push_back(p[2]);
      std::nth_element(z.begin(), z.begin() + z.size() / 2, z.end());
      s.floor_height = z[z.size() / 2];
    }
    s.covariance.fill(0.0);
    for (int i = 0; i < 6; ++i) s.covariance[i * 7] = kVariance;
  }
  if (s.leveled) {  // 공분산도 odom 축으로
    M6 turn{}, half{}, out{};
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) turn[a * 6 + b] = turn[(a + 3) * 6 + b + 3] = s.level.rotation[a * 3 + b];
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b)
        for (int k = 0; k < 6; ++k) half[a * 6 + b] += turn[a * 6 + k] * s.covariance[k * 6 + b];
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b)
        for (int k = 0; k < 6; ++k) out[a * 6 + b] += half[a * 6 + k] * turn[b * 6 + k];
    s.covariance = out;
  }
  s.started = true;
  s.stamp = stamp;
  // 실패해도 넣는다: 안 넣으면 새 곳에서 영영 못 잡는다 (KISS-ICP 와 같다)
  frame.insert(frame.end(), ground_frame.begin(), ground_frame.end());
  frame_shade.insert(frame_shade.end(), ground_frame_shade.begin(), ground_frame_shade.end());
  if (s.options.reject_free_space_points) {
    bool fresh = s.seen_depths.empty();
    if (!fresh) {
      const Pose since = compose(inverse(s.seen_depths.back().pose), s.pose);
      const V3 w = log_so3(since.rotation), r = mul(since.rotation, s.origin);
      const V3 moved{since.translation[0] + r[0] - s.origin[0], since.translation[1] + r[1] - s.origin[1], since.translation[2] + r[2] - s.origin[2]};
      fresh = dot(moved, moved) > kKeyMove * kKeyMove || dot(w, w) > kKeyTurn * kKeyTurn;
    }
    if (fresh) s.remember_depth(clipped, transpose(base_from_sensor.rotation));
  }
  const std::vector<float>* map_shade = colored ? &frame_shade : nullptr;
#ifdef SRF_ENGINE_HAS_OPENCL
  if (s.gpu) {  // 바뀐 칸만 GPU 로
    for (int slot = 0; slot < 2; ++slot) {
      VoxelMap& map = slot == 0 ? s.map : s.coarse_map;
      const double size = (slot == 0 ? 1.0 : kCoarseScale) * s.options.voxel_size;
      s.changed.clear();
      s.update_map(map, size, frame, slot == 0 ? s.map_points : s.coarse_points, &s.changed, map_shade);
      if (!s.gpu) continue;  // 고운 지도에서 GPU 를 잃었다
      try {
        mirror_sync(s.mirrors[slot], map, size, s.changed, *s.gpu, slot);
      } catch (const std::exception& error) {
        s.drop_gpu(error);
      }
    }
    return ok;
  }
#endif
  s.update_map(s.map, s.options.voxel_size, frame, s.map_points, nullptr, map_shade);
  s.update_map(s.coarse_map, kCoarseScale * s.options.voxel_size, frame, s.coarse_points, nullptr, map_shade);
  return ok;
}

namespace {

msgs::rcl_interfaces::ParameterDescriptor read_only() {
  msgs::rcl_interfaces::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}
bool positive(double value) { return value > 0.0; }

// 점마다 시각 (장 시작 = header.stamp 에서 지난 초): ROS 라이다 드라이버 관례 "t" (Ouster: UINT32 ns) · "time" (Velodyne · rslidar: FLOAT32 s).
// FLOAT32 · FLOAT64 는 초, UINT32 는 ns 로 읽는다. 그 필드가 없으면 false
bool read_times(const msgs::PointCloud2& cloud, std::vector<float>& times) {
  const msgs::PointField* field = nullptr;
  for (const auto& f : cloud.fields)
    if ((f.name == "t" || f.name == "time") && (f.datatype == msgs::PointField::FLOAT32 || f.datatype == msgs::PointField::FLOAT64 || f.datatype == msgs::PointField::UINT32))
      field = &f;
  const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (field == nullptr || cloud.is_bigendian || cloud.point_step == 0 || cloud.data.size() < count * cloud.point_step) return false;
  times.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    const std::uint8_t* p = cloud.data.data() + i * cloud.point_step + field->offset;
    if (field->datatype == msgs::PointField::FLOAT32) {
      std::memcpy(&times[i], p, 4);
    } else if (field->datatype == msgs::PointField::FLOAT64) {
      double t = 0.0;
      std::memcpy(&t, p, 8);
      times[i] = static_cast<float>(t);
    } else {
      std::uint32_t ns = 0;
      std::memcpy(&ns, p, 4);
      times[i] = static_cast<float>(ns * 1e-9);
    }
  }
  return true;
}

}  // namespace

IcpOdometryNode::IcpOdometryNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      points_topic_(declare_parameter<std::string>("points_topic", "camera/depth/color/points", read_only(),
                                                   [](const std::string& value) { return !value.empty(); })),
      odom_frame_(declare_parameter<std::string>("odom_frame", "odom")),
      base_frame_(declare_parameter<std::string>("base_frame", "base_link")),
      footprint_frame_(declare_parameter<std::string>("footprint_frame", "", read_only())),
      start_height_(declare_parameter<double>("start_height", 0.0, read_only())),
      publish_tf_(declare_parameter<bool>("publish_tf", true)),
      voxel_size_(declare_parameter<double>("voxel_size", 0.05, read_only(), positive)),
      min_range_(declare_parameter<double>("min_range", 0.2, read_only(), [](double value) { return value >= 0.0; })),
      max_range_(declare_parameter<double>("max_range", 8.0, read_only(), positive)),
      local_map_radius_(declare_parameter<double>("local_map_radius", 10.0, read_only(), positive)),
      max_iterations_(declare_parameter<std::int64_t>("max_iterations", 30, read_only(), [](std::int64_t value) { return value > 0; })),
      convergence_criterion_(declare_parameter<double>("convergence_criterion", 1e-4, read_only(), positive)),
      threads_(declare_parameter<std::int64_t>("threads", 0, read_only(), [](std::int64_t value) { return value >= 0 && value <= 1024; })),
      depth_noise_(declare_parameter<double>("depth_noise", 0.005, read_only(), [](double value) { return value >= 0.0; })),
      depth_filter_angle_(declare_parameter<double>("depth_filter_angle", 0.02, read_only(), [](double value) { return value >= 0.0 && value < 0.5; })),
      ground_segmentation_(declare_parameter<bool>("ground_segmentation", false, read_only())),
      flat_floor_(declare_parameter<bool>("flat_floor", false, read_only())),
      hold_tilt_(declare_parameter<bool>("hold_tilt", true, read_only())),
      adaptive_weight_(declare_parameter<bool>("adaptive_weight", false, read_only())),
      solution_remapping_(declare_parameter<bool>("solution_remapping", false, read_only())),
      level_to_floor_(declare_parameter<bool>("level_to_floor", false, read_only())),
      level_to_planes_(declare_parameter<bool>("level_to_planes", false, read_only())),
      photometric_(declare_parameter<bool>("photometric", false, read_only())),
      max_normal_angle_(declare_parameter<double>("max_normal_angle", 0.0, read_only(), [](double value) { return value >= 0.0 && value < 1.57; })),
      reject_depth_edges_(declare_parameter<bool>("reject_depth_edges", false, read_only())),
      photometric_depth_check_(declare_parameter<bool>("photometric_depth_check", false, read_only())),
      reject_free_space_points_(declare_parameter<bool>("reject_free_space_points", false, read_only())),
      color_noise_(declare_parameter<double>("color_noise", 0.0, read_only(), [](double value) { return value >= 0.0 && value < 1.0; })),
      motion_model_(declare_parameter<std::string>("motion_model", "constant_velocity", read_only(),
                                                   [](const std::string& value) { return value == "constant_velocity" || value == "wheel"; })),
      wheel_odom_topic_(declare_parameter<std::string>("wheel_odom_topic", "", read_only())),
      continuous_time_(declare_parameter<bool>("continuous_time", false, read_only())),
      device_(declare_parameter<std::string>("device", "auto", read_only(), [](const std::string& value) {
        return value == "auto" || value == "cuda" || value == "gpu" || value == "mps" || value == "cpu";
      })),
      enable_imu_fusion_(declare_parameter<bool>("enable_imu_fusion", false, read_only())),
      imu_topic_(declare_parameter<std::string>("imu_topic", "imu/data", read_only(), [](const std::string& value) { return !value.empty(); })),
      imu_time_offset_(declare_parameter<double>("imu_time_offset", 0.0, read_only())),
      enable_zero_velocity_update_(declare_parameter<bool>("enable_zero_velocity_update", false, read_only())),
      gyro_noise_density_(declare_parameter<double>("gyro_noise_density", IcpOdometry::Options{}.gyro_noise_density, read_only(), positive)),
      gyro_random_walk_(declare_parameter<double>("gyro_random_walk", IcpOdometry::Options{}.gyro_random_walk, read_only(), positive)),
      gyro_bias_sigma_(declare_parameter<double>("gyro_bias_sigma", IcpOdometry::Options{}.gyro_bias_sigma, read_only(), positive)),
      listener_(buffer_, *this),
      broadcaster_(*this) {
  if (min_range_.value() >= max_range_.value()) {
    throw std::invalid_argument("IcpOdometry: min_range 가 max_range 보다 작아야 한다");
  }
  const bool wheel = motion_model_.value() == "wheel";
  if (wheel && wheel_odom_topic_.value().empty()) throw std::invalid_argument("IcpOdometry: motion_model wheel 이면 wheel_odom_topic 을 정해야 한다");
  if (flat_floor_.value() && !ground_segmentation_.value()) throw std::invalid_argument("IcpOdometry: flat_floor 는 ground_segmentation 과 같이 켠다");
  if (solution_remapping_.value() && (!ground_segmentation_.value() || !hold_tilt_.value() || continuous_time_.value() || wheel)) {
    throw std::invalid_argument("IcpOdometry: solution_remapping 은 ground_segmentation · hold_tilt 와 같이, continuous_time · wheel 없이 켠다");
  }
  if (level_to_planes_.value() && !level_to_floor_.value()) throw std::invalid_argument("IcpOdometry: level_to_planes 는 level_to_floor 와 같이 켠다 (위쪽을 바닥에서 안다)");
  if (photometric_.value() && (color_noise_.value() <= 0.0 || ground_segmentation_.value() || continuous_time_.value() || wheel)) {
    throw std::invalid_argument("IcpOdometry: photometric 은 color_noise 를 켜고, ground_segmentation · continuous_time · wheel 없이 켠다 (6 자유도에서만)");
  }
  if (photometric_depth_check_.value() && !photometric_.value()) throw std::invalid_argument("IcpOdometry: photometric_depth_check 는 photometric 과 같이 켠다");
  if ((max_normal_angle_.value() > 0.0 || reject_depth_edges_.value()) && (continuous_time_.value() || wheel)) {
    throw std::invalid_argument("IcpOdometry: max_normal_angle · reject_depth_edges 는 continuous_time · wheel 없이 켠다");
  }
  if (reject_free_space_points_.value() && continuous_time_.value()) throw std::invalid_argument("IcpOdometry: reject_free_space_points 는 continuous_time 없이 켠다");
  if (enable_imu_fusion_.value() && (ground_segmentation_.value() || solution_remapping_.value() || continuous_time_.value() || wheel)) {
    throw std::invalid_argument("IcpOdometry: enable_imu_fusion 은 ground_segmentation · solution_remapping · continuous_time · wheel 없이 켠다 (6 자유도에서만)");
  }
  if (enable_zero_velocity_update_.value() && !enable_imu_fusion_.value()) throw std::invalid_argument("IcpOdometry: enable_zero_velocity_update 는 enable_imu_fusion 과 같이 켠다");
  if (level_to_floor_.value() && (ground_segmentation_.value() || continuous_time_.value() || wheel)) {
    throw std::invalid_argument("IcpOdometry: level_to_floor 는 ground_segmentation · continuous_time · wheel 없이 켠다 (6 자유도에서만)");
  }
  odometry_ = std::make_unique<IcpOdometry>(IcpOdometry::Options{voxel_size_.value(), min_range_.value(), max_range_.value(),
                                                                 local_map_radius_.value(), static_cast<int>(max_iterations_.value()),
                                                                 convergence_criterion_.value(), static_cast<unsigned>(threads_.value()),
                                                                 depth_noise_.value(), depth_filter_angle_.value(), ground_segmentation_.value(),
                                                                 flat_floor_.value(), hold_tilt_.value(),
                                                                 wheel ? IcpOdometry::MotionModel::wheel : IcpOdometry::MotionModel::constant_velocity,
                                                                 continuous_time_.value(), device_.value(), adaptive_weight_.value(),
                                                                 solution_remapping_.value(), color_noise_.value(), level_to_floor_.value(),
                                                                 level_to_planes_.value(), photometric_.value(), enable_imu_fusion_.value(),
                                                                 gyro_noise_density_.value(), gyro_random_walk_.value(), gyro_bias_sigma_.value(),
                                                                 max_normal_angle_.value(), reject_depth_edges_.value(), photometric_depth_check_.value(),
                                                                 reject_free_space_points_.value(), enable_zero_velocity_update_.value()});
  logger().info("ICP odom: 짝 찾기 장치 %s", odometry_->device().c_str());
  if (wheel) {
    wheel_subscription_ = subscribe<msgs::Odometry>(wheel_odom_topic_.value(), [this](const msgs::Odometry& odometry) {
      wheel_pose_.rotation = to_rotation(odometry.pose.pose.orientation);
      wheel_pose_.translation = {odometry.pose.pose.position.x, odometry.pose.pose.position.y, odometry.pose.pose.position.z};
      wheel_received_ = true;
    });
  }
  if (enable_imu_fusion_.value()) {
    // IMU 는 노드의 줄 밖에서 받아 쌓는다: 구름이 푸는 것보다 빨리 오면 구름의 구독이 줄을 놓지 않아 IMU 콜백의 차례가 영영 안 온다.
    // 노드가 아니라 함만 잡는다: 노드가 사라지는 동안 도는 콜백이 지워진 멤버를 만지지 않게
    imu_subscription_ = subscribe<msgs::Imu>(imu_topic_.value(), [box = imu_box_](const msgs::Imu& imu) {
      std::lock_guard<std::mutex> lock(box->mutex);
      box->samples.push_back(imu);
      if (box->samples.size() > 20000) box->samples.pop_front();
    }, QoS{200}, CallbackGroup::Reentrant);
    imu_wake_ = subscribe<msgs::Imu>(imu_topic_.value(), [this](const msgs::Imu&) { drain(); }, QoS{1});  // IMU 를 기다리던 구름을 푼다
  }
  subscription_ = subscribe<msgs::PointCloud2>(
      points_topic_.value(), [this](const msgs::PointCloud2& cloud) { on_points(cloud); }, QOS_SENSOR_DATA);
}

IcpOdometryNode::~IcpOdometryNode() { shutdown(); }  // 멤버보다 먼저: IMU 는 카메라가 멈춘 뒤에도 와서, 지워진 멤버를 만지던 콜백이 앱을 죽였다

void IcpOdometryNode::on_imu(const msgs::Imu& imu) {
  last_imu_ = imu.header.stamp - imu_time_offset_.value();
  if (!imu_mounted_ || imu.header.frame_id != imu_frame_) {
    imu_frame_ = imu.header.frame_id;
    try {
      const auto mount = buffer_.lookup_transform(base_frame_.value(), imu_frame_).transform;
      odometry_->set_imu_mount({to_rotation(mount.rotation), {}});
      imu_mounted_ = true;
    } catch (const std::exception& error) {
      logger().warn_throttle(5.0, "%s → %s TF 가 없다: 자이로 없이 돈다 — %s", base_frame_.value().c_str(), imu_frame_.c_str(), error.what());
    }
  }
  const auto& w = imu.angular_velocity;
  const auto& a = imu.linear_acceleration;
  const bool pulled = std::isfinite(a.x + a.y + a.z);
  if (std::isfinite(w.x + w.y + w.z)) odometry_->add_imu(last_imu_, {w.x, w.y, w.z}, pulled ? V3{a.x, a.y, a.z} : V3{});
}

void IcpOdometryNode::take_imu() {
  std::deque<msgs::Imu> samples;
  {
    std::lock_guard<std::mutex> lock(imu_box_->mutex);
    samples.swap(imu_box_->samples);
  }
  for (const auto& imu : samples) on_imu(imu);
}

void IcpOdometryNode::on_points(const msgs::PointCloud2& cloud) {
  if (!enable_imu_fusion_.value()) {
    process(cloud);
    return;
  }
  waiting_.push_back(cloud);
  drain();
}

void IcpOdometryNode::drain() {
  for (;;) {
    take_imu();
    if (waiting_.empty()) return;
    const double stamp = waiting_.front().header.stamp;
    const bool silent = last_imu_ < 0.0 || stamp > last_imu_ + kImuPatience;
    if (imu_mounted_ && !odometry_->imu_covers(stamp) && !silent && waiting_.size() <= kWaitForImu) return;  // 붙은 각도를 모르면 어차피 못 쓴다
    if (silent) logger().warn_throttle(5.0, last_imu_ < 0.0 ? "%s 가 안 온다: 자이로 없이 푼다" : "%s 가 구름보다 %.1f 초 늦다: 자이로 없이 푼다", imu_topic_.value().c_str(), stamp - last_imu_);
    const msgs::PointCloud2 cloud = std::move(waiting_.front());
    waiting_.pop_front();
    process(cloud);
  }
}

void IcpOdometryNode::process(const msgs::PointCloud2& cloud) {
  const double stamp = cloud.header.stamp;
  IcpOdometry::Pose base_from_cloud;
  if (cloud.header.frame_id != base_frame_.value()) {
    try {
      const auto mount = buffer_.lookup_transform(base_frame_.value(), cloud.header.frame_id).transform;
      base_from_cloud.rotation = to_rotation(mount.rotation);
      base_from_cloud.translation = {mount.translation.x, mount.translation.y, mount.translation.z};
    } catch (const std::exception& error) {
      logger().warn_throttle(5.0, "%s → %s TF 가 없다 (robot_state_publisher?): 점 구름을 버린다 — %s", base_frame_.value().c_str(),
                             cloud.header.frame_id.c_str(), error.what());
      return;
    }
  }
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!read_cloud(cloud, points, colors)) {
    logger().warn_throttle(5.0, "점 구름에 x · y · z (FLOAT32) 가 없다: 버린다");
    return;
  }
  if (frames_ > 0 && !(stamp > stamp_)) {
    logger().warn_throttle(5.0, "점 구름 시각이 안 늘었다 (%.3f): 버린다", stamp);
    return;
  }
  const bool has_color = std::any_of(cloud.fields.begin(), cloud.fields.end(), [](const msgs::PointField& f) { return f.name == "rgb"; });  // 없으면 read_cloud 가 회색으로 채운다
  std::vector<float> times;
  const bool timed = continuous_time_.value() && read_times(cloud, times);
  if (continuous_time_.value() && !timed) {
    logger().warn_throttle(5.0, "continuous_time 인데 점 구름에 점마다 시각 (t · time) 이 없다: 한 장을 한 자세로 맞춘다");
  }
  const IcpOdometry::Pose* wheel_motion = nullptr;
  IcpOdometry::Pose wheel_motion_value;
  if (motion_model_.value() == "wheel") {
    if (!wheel_received_) {
      logger().warn_throttle(5.0, "바퀴 odom (%s) 이 아직 안 왔다: 점 구름을 버린다", wheel_odom_topic_.value().c_str());
      return;
    }
    // shortcut: 가장 최근 바퀴 odom 을 쓴다 (구름 시각에 보간 안 함) — 바퀴 odom 이 구름보다 훨씬 자주 오면 충분, 어긋나면 시각 보간
    wheel_motion_value = compose(inverse(wheel_last_), wheel_pose_);
    wheel_motion = frames_ > 0 ? &wheel_motion_value : nullptr;
    wheel_last_ = wheel_pose_;
  }
  stamp_ = stamp;
  // ICP 는 시작할 때 base_frame 바로 밑 바닥이던 점을 원점으로 푼다 (odom z = 0 이 바닥)
  base_from_cloud.translation[2] += start_height_.value();
  const bool lost = !odometry_->add_frame(points, base_from_cloud, stamp, wheel_motion, timed ? &times : nullptr, has_color ? &colors : nullptr);
  const auto gyro_state = odometry_->gyro();
  gyro_used_ = gyro_state.used || (gyro_state.still && imu_mounted_);
  gyro_note_ = !enable_imu_fusion_.value()        ? "enable_imu_fusion 이 꺼져 있다"
               : gyro_state.used                  ? "회전에 쓴다"
               : last_imu_ < 0.0                  ? "안 쓴다 — IMU 가 안 온다"
               : stamp > last_imu_ + kImuPatience ? "안 쓴다 — IMU 가 구름보다 0.3 초 넘게 늦다"
               : !imu_mounted_                    ? "안 쓴다 — IMU 가 붙은 각도 (tf) 를 모른다"
               : gyro_state.resting               ? "멈춰 있다 — 자세를 그대로 둔다"
               : gyro_state.still                 ? "가만히 든 동안 영점을 배운다"
               : gyro_state.bias_sigma >= kBiasKnown ? "안 쓴다 — 영점을 아직 모른다 (2 초쯤 가만히 든다)"
                                                  : "안 쓴다 — 이 장 동안의 IMU 표본이 비었다";
  if (lost) {
    ++failures_;
    logger().warn_throttle(5.0, "ICP 실패 (짝 %d 개): 일정 속도 예측으로 간다 (누적 %llu 번)", odometry_->correspondences(),
                           static_cast<unsigned long long>(failures_));
  }
  if (!lost && odometry_->degenerate()) {
    ++degenerate_;
    logger().warn_throttle(5.0, "ICP: 안 보이는 방향이 있다 (복도 · 맨벽): 그 방향은 예측을 따르고 공분산을 키운다 (누적 %llu 장)",
                           static_cast<unsigned long long>(degenerate_));
  }
  ++frames_;
  const IcpOdometry::Pose pose = start_height_.value() == 0.0 ? odometry_->pose() : compose(odometry_->pose(), IcpOdometry::Pose{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0.0, 0.0, start_height_.value()}});
  if (frames_ == 1 || frames_ % 100 == 0) {  // 들어오는지 · 얼마나 실패하는지 가끔 알린다
    logger().info("ICP odom: %llu 장 (실패 %llu) · 점 %zu · 자세 %.2f %.2f %.2f m · 짝 %d", static_cast<unsigned long long>(frames_), static_cast<unsigned long long>(failures_),
                  points.size(), pose.translation[0], pose.translation[1], pose.translation[2], odometry_->correspondences());
    if (const auto gyro = odometry_->gyro(); enable_imu_fusion_.value()) {
      logger().info("ICP odom: 자이로 %s · bias %.4f %.4f %.4f (σ %.4f) rad/s · 시각 %.1f ms 더 늦다", gyro.used ? "씀" : gyro.resting ? "멈춤 (자세를 그대로 둔다)" : gyro.still ? "가만히 (bias 를 배운다)" : "안 씀",
                    gyro.bias[0], gyro.bias[1], gyro.bias[2], gyro.bias_sigma, 1e3 * gyro.late);
    }
  }
  if (const auto* level = odometry_->leveled()) {  // 새 자세보다 먼저 알린다: 받는 쪽이 기운 지도를 버리고 나서 새 odom 을 본다
    logger().info("ICP odom: 바닥을 봤다 — odom 을 %.1f° 세우고 높이를 맞췄다 (%s 높이 %.2f m)",
                  std::acos(std::clamp(level->rotation[8], -1.0, 1.0)) * 180.0 / math::kPi, base_frame_.value().c_str(), pose.translation[2]);
    msgs::PoseStamped leveled;
    leveled.header.stamp = stamp;
    leveled.header.frame_id = odom_frame_.value();
    leveled.pose.position = {level->translation[0], level->translation[1], level->translation[2]};
    leveled.pose.orientation = to_quaternion(level->rotation);
    publish(name() + "/leveled", leveled);
  }
  // REP 120: footprint 는 base 를 바닥 (odom z = 0) 에 내린 자리 — x · y · yaw 만. 높이 · roll · pitch 는 footprint → base 가 가진다
  // shortcut: yaw 는 base 의 앞 (x 축) 을 바닥에 비춘 방향이다. 80° 넘게 숙이면 떨린다 (footprint → base 가 상쇄해 base 자리는 맞다) — 바로 아래를 보며 걸을 일이 생기면 앞 장의 yaw 를 잇는다
  const bool planar = !footprint_frame_.value().empty();
  const double yaw = std::atan2(pose.rotation[3], pose.rotation[0]);
  const IcpOdometry::Pose footprint{exp_so3({0.0, 0.0, yaw}), {pose.translation[0], pose.translation[1], 0.0}};
  const IcpOdometry::Pose& body = planar ? footprint : pose;
  const auto& v = odometry_->velocity();  // ICP 가 푼 점 (base 에서 start_height 아래) 의 속도, base 축
  V3 linear{v[0] + v[4] * start_height_.value(), v[1] - v[3] * start_height_.value(), v[2]}, angular{v[3], v[4], v[5]};
  if (planar) {
    const M3 turn = mul(transpose(footprint.rotation), pose.rotation);
    linear = mul(turn, linear), angular = mul(turn, angular);
    linear[2] = angular[0] = angular[1] = 0.0;
  }
  msgs::Odometry odometry;
  odometry.header.stamp = stamp;
  odometry.header.frame_id = odom_frame_.value();
  odometry.child_frame_id = planar ? footprint_frame_.value() : base_frame_.value();
  odometry.pose.pose.position = {body.translation[0], body.translation[1], body.translation[2]};
  odometry.pose.pose.orientation = to_quaternion(body.rotation);
  odometry.twist.twist.linear = {linear[0], linear[1], linear[2]};
  odometry.twist.twist.angular = {angular[0], angular[1], angular[2]};
  const auto& covariance = odometry_->covariance();
  for (int i = 0; i < 36; ++i) odometry.pose.covariance[i] = covariance[i];
  for (int i = 0; i < 6; ++i) odometry.twist.covariance[i * 7] = lost ? kLostVariance : kVariance;
  publish(ODOM_TOPIC_NAME, odometry);

  if (publish_tf_.value()) {
    const auto link = [stamp](const std::string& parent, const std::string& child, const IcpOdometry::Pose& p) {
      msgs::TransformStamped transform;
      transform.header.stamp = stamp;
      transform.header.frame_id = parent;
      transform.child_frame_id = child;
      transform.transform.translation = {p.translation[0], p.translation[1], p.translation[2]};
      transform.transform.rotation = to_quaternion(p.rotation);
      return transform;
    };
    std::vector<msgs::TransformStamped> transforms{link(odom_frame_.value(), odometry.child_frame_id, body)};
    if (planar) transforms.push_back(link(footprint_frame_.value(), base_frame_.value(), compose(inverse(footprint), pose)));
    broadcaster_.send_transform(transforms);
  }
}

}  // namespace srf_localization
