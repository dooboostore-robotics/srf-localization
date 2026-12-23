// VisualOdometry: 앞단 (visual_tracker) · 시작 (visual_init) · 뒷단 (visual_window) 을 잇는다.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_localization/nodes/visual_odometry_node.hpp"
#include "visual_init.hpp"
#include "visual_tracker.hpp"
#include "visual_window.hpp"

namespace srf_localization {

using namespace visual;

namespace {

constexpr double kStartParallax = 18.0;    // px: 두 장 시작에 필요한 시차 (회전을 뺀)
constexpr double kStartTurn = 0.25;        // rad: 두 장 사이가 이보다 많이 돌았으면 시작하지 않는다
constexpr int kStartPoints = 30;           // 시작에 필요한 짝
constexpr int kKeptPoints = 35;            // 이보다 적게 남으면 시차가 없어도 keyframe
constexpr int kFewPoints = 12;             // 이보다 적게 맞으면 그 장의 자세를 믿지 않는다
constexpr double kBlindVision = 0.5, kBlindInertial = 3.0;  // s: 이만큼 이어서 못 믿으면 잃어버렸다 (IMU 가 있으면 그동안 예측으로 잇는다)
constexpr double kGiveUp = 1.0;            // s: 이만큼 못 찾으면 새로 시작한다
constexpr double kImageGap = 0.5;          // s: 영상이 이만큼 끊기면 이어 볼 수 없다
constexpr double kCornerDistance = 18.0;   // px (640 폭에서)
constexpr double kOutlier = 3.0;           // px
constexpr int kMissed = 12;                // 장: 흐려서 놓친 점을 이만큼 더 찾아 본다
constexpr std::size_t kRemembered = 400;   // 다시 찾기에 쓰는 지난 keyframe
constexpr std::size_t kPoints = 60000;     // 지도 점
constexpr double kScaleSigma = 0.05;       // 크기를 "안다" 고 하는 상대 σ. 그 뒤로도 창 안에서 계속 고쳐진다
constexpr double kFloorSlope = 0.17;       // 수평에서 10° 넘게 내려다본 점만 바닥으로 본다
constexpr double kFloorBand = 0.3;         // log: 바닥의 깊이에서 이 안 (±35 %) 이면 바닥이다. 책상 면 (0.72 m) 은 밖이다
constexpr int kFloorPoints = 20;
constexpr double kFloorSpread = 0.25;      // m
constexpr double kInertialSpan = 2.0, kInertialMemory = 12.0;  // s: 크기를 찾는 데 쓰는 keyframe 의 폭

visual::Pose from_public(const VisualOdometry::Pose& p) { return {p.rotation, p.translation}; }
VisualOdometry::Pose to_public(const visual::Pose& p) { return {p.r, p.p}; }

struct Feature {
  int id;
  Patch patch;  // 마지막 keyframe 의 무늬
  V2 at;        // px, 마지막으로 찾은 자리
  Affine affine = kNoAffine;
  V2 bearing{};  // 지금 장
  int missed = 0;
};

struct KeyPoint {
  V2 bearing;
  double rho, sigma;  // 이 keyframe 에서의 역깊이와 σ
  Descriptor code;
};
struct Remembered {  // 창에서 나간 keyframe
  visual::Pose camera;
  std::vector<KeyPoint> points;
};
struct Described {  // 창 안 keyframe 의 특징점
  int feature;
  V2 bearing;
  Descriptor code;
};

}  // namespace

struct VisualOdometry::Impl {
  using BodyState = visual::State;
  explicit Impl(Options o) : options(o) {
    window.options.imu = {o.gyro_noise_density, o.gyro_random_walk, o.accel_noise_density, o.accel_random_walk};
  }

  Options options;
  Camera camera;
  double focal = 0.0;
  visual::Pose base_from_camera, base_from_body, body_from_camera;
  bool mounted = false;

  State state = State::starting;
  Stats stats;
  bool scale_known = false;
  Pose output;
  std::array<double, 6> output_velocity{};
  std::optional<std::pair<double, visual::Pose>> last_output;

  std::deque<ImuSample> imu;
  double rest_sum = 0.0;
  int rest_count = 0;

  Window window;
  std::vector<Feature> features;
  std::map<int, std::vector<Described>> described;  // keyframe id → 점
  std::vector<Remembered> remembered;
  std::vector<Point> cloud;
  std::map<int, std::uint8_t> gray_of;  // 점 id → 밝기 (지도의 색)
  std::size_t segment = 0;           // cloud 에서 지금 구간이 시작하는 곳
  int next_feature = 0, next_frame = 0;
  double last_stamp = -1.0;
  Preintegration pending;            // 마지막 keyframe 에서 지난 장까지
  visual::Pose previous_camera;      // 지난 장의 카메라 (world_from_camera)
  visual::Pose moved;                // 지난 두 장 사이의 움직임
  double blind_since = -1.0;
  double lost_at = 0.0;

  // 시작
  double reference_stamp = 0.0;
  visual::Pose start_camera;         // 새 구간의 첫 카메라 (world)
  double start_depth = 1.0;          // 새 구간의 가운데 깊이
  std::map<int, V2> reference_bearing, middle_bearing;

  // 크기 찾기
  struct History {
    int id;
    double time;
    InertialKey key;
  };
  std::deque<History> history;
  double last_scale = 0.0;

  // ── 카메라 ──
  V2 undistort(const V2& px) const {
    const double x0 = (px[0] - camera.cx) / camera.fx, y0 = (px[1] - camera.cy) / camera.fy;
    const auto& d = camera.distortion;
    double x = x0, y = y0;
    if (d == std::array<double, 5>{}) return {x, y};
    for (int i = 0; i < 8; ++i) {
      const double r2 = x * x + y * y, radial = 1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
      x = (x0 - (2.0 * d[2] * x * y + d[3] * (r2 + 2.0 * x * x))) / radial;
      y = (y0 - (d[2] * (r2 + 2.0 * y * y) + 2.0 * d[3] * x * y)) / radial;
    }
    return {x, y};
  }
  V2 distort(const V3& ray) const {
    const double x = ray[0] / ray[2], y = ray[1] / ray[2], r2 = x * x + y * y;
    const auto& d = camera.distortion;
    const double radial = 1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
    return {camera.fx * (x * radial + 2.0 * d[2] * x * y + d[3] * (r2 + 2.0 * x * x)) + camera.cx, camera.fy * (y * radial + d[2] * (r2 + 2.0 * y * y) + 2.0 * d[3] * x * y) + camera.cy};
  }
  double pixels(double at_640) const { return at_640 * camera.width / 640.0; }

  // ── IMU ──
  bool integrate(Preintegration& pre, double from, double to) const { return visual::integrate(imu, pre, from, to, window.options.imu); }
  BodyState propagate(const WindowFrame& key, const Preintegration& pre) const;

  // ── 앞단 ──
  void track(const Pyramid& pyramid, const M3& now_from_last) {
    for (auto& f : features) {
      const V3 ray = now_from_last * V3{f.bearing[0], f.bearing[1], 1.0};
      if (ray[2] < 0.1) {
        ++f.missed;
        continue;
      }
      V2 at = distort(ray);
      Affine affine = f.affine;
      if (f.patch.find(pyramid, at, affine)) {
        f.at = at, f.affine = affine, f.bearing = undistort(at), f.missed = 0;
      } else {
        f.bearing = {ray[0] / ray[2], ray[1] / ray[2]};
        ++f.missed;
      }
    }
    std::erase_if(features, [](const Feature& f) { return f.missed > kMissed; });
  }
  [[nodiscard]] int seen_now() const {
    return static_cast<int>(std::count_if(features.begin(), features.end(), [](const Feature& f) { return f.missed == 0; }));
  }

  // 지금 장을 keyframe 으로: 틀을 바꾸고 빈 자리에 새 점을 뽑는다
  void take_key(const Pyramid& pyramid, int frame) {
    std::erase_if(features, [](const Feature& f) { return f.missed > 0; });
    std::vector<V2> taken;
    for (auto& f : features) f.patch = Patch(pyramid, f.at), f.affine = kNoAffine, taken.push_back(f.at);
    const auto wanted = static_cast<std::size_t>(std::max(0, options.max_features - static_cast<int>(features.size())));
    for (const auto& c : find_corners(pyramid.level[0], taken, wanted, pixels(kCornerDistance))) {
      const V2 bearing = undistort(c.at);
      features.push_back({next_feature, Patch(pyramid, c.at), c.at, kNoAffine, bearing, 0});
      if (frame >= 0) {
        Landmark l;
        l.anchor = frame, l.bearing = bearing, l.guess = floor_rho(window.camera(window.frames[window.frame_index(frame)]), bearing), l.rho = l.guess > 0.0 ? l.guess : window.mean_rho;
        window.landmarks[next_feature] = l;
      }
      ++next_feature;
    }
    if (frame >= 0) {
      auto& d = described[frame];
      d.clear();
      for (const auto& f : features) d.push_back({f.id, f.bearing, describe(pyramid, f.at)});
    }
    stats.keyframes += frame >= 0;
  }

  void restart(const Pyramid& pyramid, double stamp) {  // 지금 장을 기준으로 두 장 시작을 다시
    window.clear(), window.inertial = false, features.clear(), described.clear(), history.clear();
    remembered.clear(), segment = cloud.size();  // 앞 구간과 크기가 달라 견줄 수 없다
    scale_known = false, window.height = 0.0;
    last_scale = 0.0;
    pending = Preintegration();
    middle_bearing.clear(), reference_bearing.clear();
    reference_stamp = stamp;
    take_key(pyramid, -1);
    for (const auto& f : features) reference_bearing[f.id] = f.bearing;
  }

  // ── 시작 ──
  bool try_start(const Pyramid& pyramid, double stamp) {
    std::vector<Match> matches;
    std::vector<int> ids;
    for (const auto& f : features) {
      if (f.missed > 0) continue;
      const V2& a = reference_bearing.at(f.id);
      matches.push_back({{a[0], a[1], 1.0}, {f.bearing[0], f.bearing[1], 1.0}}), ids.push_back(f.id);
    }
    if (static_cast<int>(matches.size()) < kStartPoints) {
      restart(pyramid, stamp);
      return false;
    }
    const M3 body_to_camera = t(body_from_camera.r);
    const bool gyro = options.imu_fusion && !pending.broken && pending.dt > 0.0;
    const M3 rotation = gyro ? body_to_camera * t(pending.r) * body_from_camera.r : rotation_between(matches, kIdentity, focal);
    const double need = pixels(kStartParallax);
    // 자이로가 없으면 옆으로 간 것과 돈 것이 서로 닮았다: 회전을 먼저 빼면 시차까지 빠진다. 화면이 움직인 양으로 문을 열고, 아래에서 푼 답의 회전으로 다시 잰다
    double moved_px = parallax(matches, gyro ? rotation : kIdentity, focal);
    if (middle_bearing.empty() && moved_px > 0.5 * need)
      for (const auto& f : features)
        if (f.missed == 0) middle_bearing[f.id] = f.bearing;
    if (moved_px < need) return false;
    auto answers = motions_between(matches, rotation, focal, false);
    // 셋째 장으로 가른다: 그 답으로 세운 점들이 가운데 장에도 맞아야 한다
    double best = 1e300, second = 1e300;
    const Motion* chosen = nullptr;
    for (const auto& answer : answers) {
      if (answer.cost > 3.0 * answers.front().cost + 0.05 || answer.inliers < 0.6 * static_cast<double>(matches.size())) continue;
      std::vector<PointSeen> points;
      for (std::size_t i = 0; i < matches.size(); ++i) {
        const auto at = middle_bearing.find(ids[i]);
        const double rho = inverse_depth(matches[i], answer.second_from_first);
        if (at != middle_bearing.end() && rho > 0.0) points.push_back({matches[i].first, {}, rho, at->second});
      }
      if (points.size() < 20) continue;
      visual::Pose middle{exp_so3(0.5 * log_so3(answer.second_from_first.r)), 0.5 * answer.second_from_first.p};
      solve_pose(points, middle, focal, {});
      double cost = answer.cost;
      for (const auto& p : points) {
        const V3 x = middle.r * p.ray + p.rho * middle.p;
        const double dx = focal * (x[0] / x[2] - p.at[0]), dy = focal * (x[1] / x[2] - p.at[1]);
        cost += (x[2] > 0.0 ? std::log1p(dx * dx + dy * dy) : 10.0) / static_cast<double>(points.size());
      }
      if (cost < best) second = best, best = cost, chosen = &answer;
      else second = std::min(second, cost);
    }
    if (chosen != nullptr) {
      moved_px = parallax(matches, chosen->second_from_first.r, focal);
      if (norm(log_so3(chosen->second_from_first.r)) > kStartTurn) {  // 도는 중에는 시작하지 않는다: 이동이 적어 깊이가 틀리고, 곧 다른 데를 본다
        restart(pyramid, stamp);
        return false;
      }
      if (moved_px < need) return false;
    }
    if (chosen == nullptr || (second < 1.3 * best && moved_px < 2.5 * need)) return false;  // 두 답이 비슷하다 (평면): 시차가 더 생기기를 기다린다

    window.clear();
    window.inertial = false;
    window.options.focal = focal;
    window.body_from_camera = {body_from_camera.r, {}};  // 크기를 모르는 동안 카메라 – IMU 거리는 넣을 수 없다: 몸 = 카메라 자리, IMU 방향
    std::vector<double> depths;
    for (const auto& m : matches)
      if (const double rho = inverse_depth(m, chosen->second_from_first); rho > 0.0) depths.push_back(1.0 / rho);
    if (depths.empty()) return false;
    std::nth_element(depths.begin(), depths.begin() + static_cast<std::ptrdiff_t>(depths.size() / 2), depths.end());
    const double unit_length = start_depth / depths[depths.size() / 2];
    window.mean_rho = 1.0 / start_depth;
    const visual::Pose first = start_camera, second_from_first{chosen->second_from_first.r, unit_length * chosen->second_from_first.p};
    const visual::Pose now = first * inverse(second_from_first), camera_from_body = inverse(window.body_from_camera);
    WindowFrame a, b;
    a.id = next_frame++, a.time = reference_stamp, a.state.pose = first * camera_from_body;
    b.id = next_frame++, b.time = stamp, b.state.pose = now * camera_from_body, b.imu = std::exchange(pending, Preintegration());
    window.frames.push_back(a), window.frames.push_back(std::move(b));
    for (std::size_t i = 0; i < matches.size(); ++i) {
      const double rho = inverse_depth(matches[i], chosen->second_from_first) / unit_length;
      if (!(rho > 0.0)) continue;
      Landmark l;
      l.anchor = a.id, l.bearing = {matches[i].first[0], matches[i].first[1]}, l.rho = rho, l.known = true;
      l.seen.push_back({window.frames[1].id, {matches[i].second[0], matches[i].second[1]}});
      window.landmarks[ids[i]] = l;
    }
    std::erase_if(features, [&](const Feature& f) { return window.landmarks.count(f.id) == 0; });
    window.anchor_gauge();
    window.optimize(15);
    cull();
    if (seen_now() < kFewPoints) {
      restart(pyramid, stamp);
      return false;
    }
    remember_history(window.frames[0]), remember_history(window.frames[1]);
    take_key(pyramid, window.frames[1].id);
    update_mean_depth();
    previous_camera = window.camera(window.frames.back());
    moved = {};
    state = State::tracking;
    blind_since = -1.0;
    return true;
  }

  // ── 창 ──
  void cull() {  // 틀린 짝을 버린다: 이 점의 관측이 어긋나면 점째로
    std::vector<int> bad;
    for (auto& [id, l] : window.landmarks) {
      if (l.seen.empty()) continue;
      double worst = 0.0, sum = 0.0;
      for (const auto& s : l.seen) {
        const double e = window.error(l, s);
        worst = std::max(worst, e), sum += e;
      }
      if (sum / static_cast<double>(l.seen.size()) > pixels(kOutlier) || worst > pixels(3.0 * kOutlier)) bad.push_back(id);
    }
    for (const int id : bad) window.landmarks.erase(id);
    std::erase_if(features, [&](const Feature& f) { return window.landmarks.count(f.id) == 0; });
  }
  void update_mean_depth() {
    std::vector<double> rho;
    const auto now = inverse(window.camera(window.frames.back()));
    for (const auto& f : features) {
      const auto at = window.landmarks.find(f.id);
      if (at == window.landmarks.end() || at->second.seen.empty()) continue;  // 깊이를 아는 점만 쓰면 가까운 쪽으로 치우친다: 시차가 모자랄 때는 가깝게 틀린 점만 "안다" 가 된다
      const double depth = (now * window.world(at->second))[2];
      if (depth > 0.0) rho.push_back(1.0 / depth);
    }
    if (rho.size() < 10) return;
    std::nth_element(rho.begin(), rho.begin() + static_cast<std::ptrdiff_t>(rho.size() / 2), rho.end());
    window.mean_rho = rho[rho.size() / 2];
  }
  void store(const WindowFrame& f) {  // 창에서 나가는 keyframe 을 기억한다 (다시 찾기 · 지도)
    const auto at = described.find(f.id);
    if (at == described.end()) return;
    Remembered r{window.camera(f), {}};
    for (const auto& d : at->second) {
      const auto l = window.landmarks.find(d.feature);
      if (l == window.landmarks.end() || !l->second.known || l->second.seen.size() < 2) continue;
      const V3 world = window.world(l->second);
      const double depth = (inverse(r.camera) * world)[2];
      if (depth <= 0.0) continue;
      r.points.push_back({d.bearing, 1.0 / depth, 1.0 / (depth * l->second.rho * std::sqrt(l->second.information + 1e-9)), d.code});
      if (l->second.anchor == f.id && l->second.information * l->second.rho * l->second.rho > 100.0 && cloud.size() < kPoints)
        cloud.push_back({{static_cast<float>(world[0]), static_cast<float>(world[1]), static_cast<float>(world[2])}, gray_of.count(d.feature) ? gray_of[d.feature] : std::uint8_t{128}});
    }
    described.erase(at);
    if (r.points.size() < 15) return;
    if (remembered.size() >= kRemembered) remembered.erase(remembered.begin());  // shortcut: 오래된 것부터 잊는다 (약 1 – 2 분), 오래 걷고 나서 처음 곳을 다시 찾아야 하면 자리로 솎는다
    remembered.push_back(std::move(r));
  }

  void remember_history(const WindowFrame& f) {
    if (!options.imu_fusion || scale_known) return;
    History h{f.id, f.time, {f.state.pose.r, f.state.pose.p, f.imu}};
    if (history.empty()) h.key.imu = Preintegration();
    history.push_back(std::move(h));
    while (history.size() > 4 && history.back().time - history.front().time > kInertialMemory) history.pop_front();
  }

  // ── 바닥 (camera_height) ──
  // 바닥은 world 에 고정된 평면 (z = window.floor_z) 이고, 카메라는 대체로 거기서 camera_height 위에 있다 (걸음마다 10 cm 쯤 달라도 된다)
  // shortcut: 오래 앉거나 들어 올리면 그만큼 크기가 틀린다 — IMU 를 쓰면 이 가정이 없다
  [[nodiscard]] bool uses_floor() const { return !options.imu_fusion && options.camera_height > 0.0; }
  // 바닥에 있는 점이라면 그 시선의 역깊이. 바닥을 모르거나 내려다보지 않으면 0
  [[nodiscard]] double floor_rho(const visual::Pose& at, const V2& bearing) const {
    if (!uses_floor()) return 0.0;
    const V3 ray = at.r * V3{bearing[0], bearing[1], 1.0};
    const double height = scale_known ? at.p[2] - window.floor_z : options.camera_height;
    return height > 0.2 && -ray[2] > kFloorSlope * norm(ray) ? -ray[2] / height : 0.0;
  }
  // 바닥답게 두 방향으로 퍼져 있나 (좁은 쪽 표준편차): 벽의 가로 띠 · 책상 모서리는 한 줄이다
  static bool wide(const std::vector<V3>& points, double scale) {
    double mx = 0, my = 0, xx = 0, xy = 0, yy = 0;
    const double n = static_cast<double>(points.size());
    for (const auto& p : points) mx += p[0] / n, my += p[1] / n;
    for (const auto& p : points) xx += (p[0] - mx) * (p[0] - mx) / n, xy += (p[0] - mx) * (p[1] - my) / n, yy += (p[1] - my) * (p[1] - my) / n;
    return scale * std::sqrt(std::max(0.0, 0.5 * (xx + yy - std::sqrt((xx - yy) * (xx - yy) + 4.0 * xy * xy)))) > kFloorSpread;
  }
  void use_floor() {
    if (!uses_floor()) return;
    std::vector<std::pair<double, V3>> ratio;  // log (지금 역깊이 / 바닥이라면의 역깊이) = log (지금 단위 → 미터)
    int on_floor = 0, below = 0;
    for (auto& [id, l] : window.landmarks) {
      const double floor = floor_rho(window.camera(window.frames[window.frame_index(l.anchor)]), l.bearing);
      l.floor = false;
      if (floor <= 0.0 || l.information * l.rho * l.rho < 16.0) continue;
      const double gap = std::log(l.rho / floor);
      ratio.emplace_back(gap, window.world(l));
      below += scale_known && gap < -kFloorBand;
      if (scale_known && std::abs(gap) < kFloorBand) l.floor = true, ++on_floor;
    }
    // 바닥 밑에 점이 많으면 바닥이 아니다 (의자 · 책상을 바닥으로 잡았다): 다시 찾는다
    if (on_floor >= kFloorPoints && 2 * below < on_floor) floor_doubted = false;
    if ((on_floor >= kFloorPoints && 2 * below < on_floor) || static_cast<int>(ratio.size()) < kFloorPoints) return;
    // 바닥은 가장 낮은 큰 무리다: 높이가 ±7 % 안에 모인 점이 가장 많은 자리, 비슷하면 낮은 쪽
    std::sort(ratio.begin(), ratio.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::size_t best = 0, count = 0;
    for (std::size_t i = 0, j = 0; i < ratio.size(); ++i) {
      while (ratio[i].first - ratio[j].first > 0.14) ++j;
      if (static_cast<double>(i - j + 1) > 1.3 * static_cast<double>(count)) count = i - j + 1, best = j;
    }
    if (count < static_cast<std::size_t>(kFloorPoints) || count * 3 < ratio.size()) return;
    const double scale = std::exp(ratio[best + count / 2].first);
    std::vector<V3> chosen;
    for (std::size_t i = best; i < best + count; ++i) chosen.push_back(ratio[i].second);
    if (!wide(chosen, scale)) return;
    if (scale_known) ++stats.scale_breaks;
    rescale(kIdentity, scale, scale_known ? window.camera(window.frames.back()).p : start_camera.p);
    if (!scale_known) window.floor_z = start_camera.p[2] - options.camera_height, window.height = options.camera_height;
    scale_known = true, floor_doubted = false;
    previous_camera = window.camera(window.frames.back()), moved = {};
  }
  bool floor_doubted = false;  // 깊이를 아는 점이 끊긴 채 이어 왔다: 바닥을 다시 볼 때까지 미터라고 하지 않는다

  // 지금 구간의 창과 지도를 origin 둘레로 세우고 (level) scale 배 한다
  void rescale(const M3& level, double scale, const V3& origin) {
    const auto metric = [&](const V3& p) { return level * (scale * (p - origin)) + origin; };
    for (auto& f : window.frames) f.state.pose = {orthonormal(level * f.state.pose.r), metric(f.state.pose.p)};
    for (auto& [id, l] : window.landmarks) l.rho /= scale, l.guess /= scale, l.information *= scale * scale;
    window.mean_rho /= scale;
    window.rescale_prior(scale, origin);
    for (auto& r : remembered) {
      r.camera = {orthonormal(level * r.camera.r), metric(r.camera.p)};
      for (auto& p : r.points) p.rho /= scale, p.sigma /= scale;
    }
    for (std::size_t i = segment; i < cloud.size(); ++i) {
      auto& p = cloud[i];
      const V3 at = metric({p.at[0], p.at[1], p.at[2]});
      p.at = {static_cast<float>(at[0]), static_cast<float>(at[1]), static_cast<float>(at[2])};
    }
  }

  // 크기를 찾는다. 찾으면 창 · 지도를 미터로, 위쪽을 중력에 맞춘다
  void try_scale() {
    for (auto& h : history)  // 창 안의 자세는 아직 고쳐진다
      if (const int i = window.frame_index(h.id); i >= 0) h.key.r = window.frames[i].state.pose.r, h.key.camera = window.frames[i].state.pose.p;
    if (history.size() < 8 || history.back().time - history.front().time < kInertialSpan) return;
    std::vector<InertialKey> keys;
    for (const auto& h : history) keys.push_back(h.key);
    std::size_t from = 0;
    while (from < history.size() && history[from].id != window.frames.front().id) ++from;
    if (from == history.size()) return;
    const auto a = align_inertial(std::move(keys), body_from_camera.p, window.options.imu, window.options.gravity, from);
    if (!a) return;
    stats.scale_sigma = a->scale_sigma;
    const double change = last_scale > 0.0 ? std::abs(std::log(a->scale / last_scale)) : 1.0;
    last_scale = a->scale;
    if (a->fit > 3.0)  // 영상 자세와 IMU 가 맞지 않는다: 크기가 도중에 바뀐 (제자리 돌기 · 맨벽) 옛 쪽을 버린다
      for (std::size_t i = history.size() / 4; i > 0; --i) history.pop_front();
    if (a->scale_sigma > kScaleSigma || change > 0.05 || a->fit > 2.0 || norm(a->ba) > 1.0 || norm(a->bg) > 0.2) return;
    const M3 level = shortest_rotation(unit(-1.0 * a->gravity), {0, 0, 1});
    rescale(level, a->scale, start_camera.p);  // 여기까지 몸 = 카메라 자리
    for (std::size_t i = 0; i < window.frames.size(); ++i) {
      auto& f = window.frames[i];
      f.state.pose.p = f.state.pose.p - f.state.pose.r * body_from_camera.p;
      f.state.v = level * a->v[from + i];
      f.state.bg = a->bg, f.state.ba = a->ba;
      f.imu.repropagate(a->bg, a->ba, window.options.imu);
    }
    window.body_from_camera = body_from_camera;
    window.inertial = true;
    auto information = a->information;  // 속도는 영상 좌표에서 잰 것: 세운 좌표로 돌린다 (bias 는 몸 좌표라 그대로)
    std::array<double, 81> turn{}, half{}, whole{};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) turn[i * 9 + j] = level[i * 3 + j], turn[(3 + i) * 9 + 3 + j] = turn[(6 + i) * 9 + 6 + j] = i == j ? 1.0 : 0.0;
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 9; ++j)
        for (int k = 0; k < 9; ++k) half[i * 9 + j] += turn[i * 9 + k] * information[k * 9 + j];
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 9; ++j)
        for (int k = 0; k < 9; ++k) whole[i * 9 + j] += half[i * 9 + k] * turn[j * 9 + k];
    window.anchor_inertial(whole);
    scale_known = true;
    history.clear();
    window.optimize(10);
    previous_camera = window.camera(window.frames.back());
    moved = {};
  }

  // ── 한 장 ──
  bool step(const Pyramid& pyramid, double stamp) {
    const double dt = stamp - last_stamp;
    WindowFrame& key = window.frames.back();
    const bool imu_ok = options.imu_fusion && !pending.broken;
    stats.imu_missing = options.imu_fusion && !imu_arrived;  // 이번 장까지의 구간만: pending.broken 은 다음 keyframe 까지 남아, 서 있으면 한 번 끊긴 것이 계속 끊긴 것으로 보인다
    if (!stats.imu_missing) imu_missing_since = -1.0;
    else if (imu_missing_since < 0.0) imu_missing_since = last_stamp;
    else if (window.inertial && stamp - imu_missing_since > kBlindInertial) {  // 영상만으로 이어 가면 크기가 흐른다: 미터라고 계속 말하지 않는다
      lose(stamp);
      remembered.clear(), scale_known = false;  // 아는 지도에 다시 붙지도 않는다
      return false;
    }
    // 예측
    BodyState predicted;
    if (imu_ok) {
      predicted = propagate(key, pending);
      if (!window.inertial) predicted.pose.p = (previous_camera * moved).p;  // 크기를 모르니 자리는 등속으로, 회전만 자이로
    } else {
      predicted.pose = (previous_camera * moved) * inverse(window.body_from_camera);
      predicted.v = key.state.v, predicted.bg = key.state.bg, predicted.ba = key.state.ba;
    }
    visual::Pose guess = predicted.pose * window.body_from_camera;
    if (!imu_ok) {
      guess.r = previous_camera.r * t(rotation_of_images(last_pyramid, pyramid, {camera.fx, camera.fy, camera.cx, camera.cy}, t(guess.r) * previous_camera.r));
      predicted.pose = guess * inverse(window.body_from_camera);
    }
    track(pyramid, t(guess.r) * previous_camera.r);

    // 자세만 먼저: 틀린 짝을 가린다
    std::vector<PointSeen> points;
    std::vector<int> ids;
    int known = 0;
    for (const auto& f : features) {
      if (f.missed > 0) continue;
      const Landmark& l = window.landmarks.at(f.id);
      known += l.known;
      const visual::Pose anchor = window.camera(window.frames[window.frame_index(l.anchor)]);
      points.push_back({anchor.r * V3{l.bearing[0], l.bearing[1], 1.0}, anchor.p, l.rho, f.bearing, l.known ? 1.0 / std::sqrt(l.information + 1e-9) : window.mean_rho}), ids.push_back(f.id);
    }
    int good = 0;
    visual::Pose camera_from_world = inverse(guess);
    if (static_cast<int>(points.size()) >= kFewPoints) {
      std::vector<double> errors;
      const double depth = 1.0 / window.mean_rho;
      const PosePrior prior = window.inertial && imu_ok ? PosePrior{0.02 + 0.3 * pending.dt * pending.dt, 0.01 + 0.02 * pending.dt} : PosePrior{0.3 * depth, imu_ok ? 0.02 : 0.2};
      solve_pose(points, camera_from_world, focal, prior, &errors);
      std::vector<int> bad;
      for (std::size_t i = 0; i < errors.size(); ++i) {
        good += errors[i] < pixels(kOutlier);
        if (errors[i] > pixels(2.0 * kOutlier)) bad.push_back(ids[i]);
      }
      if (good >= kFewPoints && good * 2 >= static_cast<int>(points.size()))  // 맞는 쪽이 많을 때만 틀린 짝을 지운다
        std::erase_if(features, [&](const Feature& f) { return std::binary_search(bad.begin(), bad.end(), f.id); });
      else
        good = std::min(good, kFewPoints - 1);
    }
    const bool trusted = good >= kFewPoints;
    if (trusted) {
      predicted.pose = inverse(camera_from_world) * inverse(window.body_from_camera);
      blind_since = -1.0;
    } else {
      if (blind_since < 0.0) blind_since = last_stamp;
      const bool carried = window.inertial && imu_ok;
      if (stamp - blind_since > (carried ? kBlindInertial : kBlindVision)) {
        lose(stamp);
        return false;
      }
      if (!carried) {  // 이 장은 건너뛴다: 다음 장에서 다시 본다
        stats.tracked = good;
        return false;
      }
    }

    WindowFrame now;
    now.id = next_frame++, now.time = stamp, now.imu = std::move(pending);
    now.state.pose = predicted.pose, now.state.v = predicted.v, now.state.bg = predicted.bg, now.state.ba = predicted.ba;
    window.frames.push_back(std::move(now));
    const int id = window.frames.back().id;
    if (trusted)
      for (const auto& f : features)
        if (f.missed == 0) window.landmarks.at(f.id).seen.push_back({id, f.bearing});
    const double cost = window.optimize(trusted ? 4 : 2);
    if (window.inertial) stats.residual += (cost - stats.residual) / static_cast<double>(++inertial_frames);
    if (trusted) cull();
    stats.tracked = trusted ? static_cast<int>(std::count_if(features.begin(), features.end(), [&](const Feature& f) { return f.missed == 0; })) : good;
    if (!std::isfinite(window.cost())) {
      lose(stamp);
      return false;
    }
    if (window.inertial) {  // 말이 안 되는 상태: 크기를 잃었다
      const BodyState& s = window.frames.back().state;
      if (norm(s.v) > 8.0 || norm(s.ba) > 2.0 || norm(s.bg) > 0.5) {
        lose(stamp);
        return false;
      }
    }

    // keyframe 인가
    const visual::Pose camera_now = window.camera(window.frames.back()), camera_key = window.camera(window.frames[window.frames.size() - 2]);
    const M3 now_from_key = t(camera_now.r) * camera_key.r;
    std::vector<Match> since;
    int kept = 0;
    const int key_id = window.frames[window.frames.size() - 2].id;
    for (const auto& f : features) {
      if (f.missed > 0) continue;
      const auto& l = window.landmarks.at(f.id);
      ++kept;
      const V2* before = l.anchor == key_id ? &l.bearing : nullptr;
      for (const auto& s : l.seen)
        if (s.frame == key_id) before = &s.at;
      if (before != nullptr) since.push_back({{(*before)[0], (*before)[1], 1.0}, {f.bearing[0], f.bearing[1], 1.0}});
    }
    const double since_key = stamp - window.frames[window.frames.size() - 2].time;
    const double apart = parallax(since, now_from_key, focal), enough = pixels(options.keyframe_parallax);
    const bool far = apart > enough;
    // 점이 줄었어도 시차가 없으면 기다린다: 맨벽의 잡음 점은 금방 사라지는데, 그때마다 만들면 창이 몇 십 cm 로 좁아져 깊이도 크기도 못 잇는다
    const bool few = kept < 0.6 * key_points && (apart > 0.4 * enough || kept < kKeptPoints);
    const bool turned_away = norm(log_so3(now_from_key)) > 0.2;
    // 안 보여서 IMU 로 잇는 동안에도 keyframe 을 만든다: 새로 보이기 시작한 것을 뽑아야 다시 붙는다
    if (trusted ? since_key > 0.06 && (far || few || turned_away) : since_key > 0.2) {
      int linked = 0;
      for (const auto& f : features) linked += f.missed == 0 && window.landmarks.at(f.id).known;
      if (linked < 15 && !window.inertial) ++stats.scale_breaks, floor_doubted = true;
      take_key(pyramid, id);
      key_points = static_cast<int>(features.size());
      sample_gray(pyramid);
      remember_history(window.frames.back());
      if (static_cast<int>(window.frames.size()) > options.window) {
        store(window.frames.front());
        window.marginalize_front();
        std::erase_if(features, [&](const Feature& f) { return window.landmarks.count(f.id) == 0; });
      }
      update_mean_depth();
      pending = Preintegration(window.frames.back().state.bg, window.frames.back().state.ba);
      if (options.imu_fusion && !scale_known) try_scale();
      use_floor();
    } else {
      last_state = window.frames.back().state;
      drop_last();
    }
    const visual::Pose camera_after = far_key(id) ? window.camera(window.frames.back()) : camera_now;
    moved = dt > 0.0 ? inverse(previous_camera) * camera_after : visual::Pose{};
    previous_camera = camera_after;
    return true;
  }
  bool imu_arrived = true;
  double imu_missing_since = -1.0;
  int key_points = 0;
  std::int64_t inertial_frames = 0;
  BodyState last_state;
  [[nodiscard]] bool far_key(int id) const { return window.frames.back().id == id; }

  void drop_last() {  // keyframe 이 아닌 장은 흔적을 남기지 않는다. 사전적분은 이어서 쌓는다
    const int id = window.frames.back().id;
    pending = std::move(window.frames.back().imu);
    for (auto& [_, l] : window.landmarks)
      if (!l.seen.empty() && l.seen.back().frame == id) l.seen.pop_back();
    window.frames.pop_back();
  }
  void sample_gray(const Pyramid& pyramid) {
    for (const auto& f : features) gray_of[f.id] = static_cast<std::uint8_t>(pyramid.level[0].at(static_cast<int>(f.at[0]), static_cast<int>(f.at[1])));
    while (!gray_of.empty() && !window.landmarks.empty() && gray_of.begin()->first < window.landmarks.begin()->first) gray_of.erase(gray_of.begin());
  }

  // ── 잃어버림 · 다시 찾기 ──
  void lose(double stamp) {
    while (!window.frames.empty()) {  // 창의 keyframe 도 다시 찾기에 쓴다
      store(window.frames.front());
      window.frames.pop_front();
      std::erase_if(window.landmarks, [&](const auto& l) { return window.frame_index(l.second.anchor) < 0; });
    }
    window.clear();
    features.clear(), described.clear(), history.clear();
    state = State::lost;
    lost_at = stamp;
    ++stats.lost;
  }

  bool relocalize(const Pyramid& pyramid, double stamp) {
    std::vector<V2> px;
    std::vector<V2> bearing;
    std::vector<Descriptor> code;
    for (const auto& c : find_corners(pyramid.level[0], {}, 400, pixels(0.6 * kCornerDistance))) px.push_back(c.at), bearing.push_back(undistort(c.at)), code.push_back(describe(pyramid, c.at));
    struct Candidate {
      const Remembered* key;
      std::vector<std::pair<int, int>> pairs;  // 지금 · 그때
    };
    std::vector<Candidate> candidates;
    for (const auto& key : remembered) {
      Candidate c{&key, {}};
      for (std::size_t j = 0; j < key.points.size(); ++j) {
        int best = 257, second = 257, at = -1;
        for (std::size_t i = 0; i < code.size(); ++i) {
          const int d = difference(code[i], key.points[j].code);
          if (d < best) second = best, best = d, at = static_cast<int>(i);
          else if (d < second) second = d;
        }
        if (best < 70 && best < 0.8 * second) c.pairs.emplace_back(at, static_cast<int>(j));
      }
      if (c.pairs.size() >= 15) candidates.push_back(std::move(c));
    }
    std::stable_sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.pairs.size() > b.pairs.size(); });
    const auto seen = [&](const Remembered& key, const std::pair<int, int>& pair) {
      const auto& p = key.points[pair.second];
      return PointSeen{key.camera.r * V3{p.bearing[0], p.bearing[1], 1.0}, key.camera.p, p.rho, bearing[pair.first], p.sigma};
    };
    for (std::size_t n = 0; n < std::min<std::size_t>(5, candidates.size()); ++n) {
      const auto& c = candidates[n];
      std::vector<Match> matches;
      std::vector<PointSeen> points;
      for (const auto& pair : c.pairs) {
        const auto& p = c.key->points[pair.second];
        matches.push_back({{p.bearing[0], p.bearing[1], 1.0}, {bearing[pair.first][0], bearing[pair.first][1], 1.0}});
        points.push_back(seen(*c.key, pair));
      }
      const M3 turn = rotation_between(matches, kIdentity, focal) * t(c.key->camera.r);
      visual::Pose camera_from_world{turn, -1.0 * (turn * c.key->camera.p)};
      if (solve_pose(points, camera_from_world, focal, {}) < 12) continue;
      // keyframe 하나의 점은 화면 한쪽에 몰려 자세가 크게 틀린다: 그 답에 맞는 다른 keyframe 들의 짝까지 모아 다시 푼다
      std::vector<double> errors;
      std::map<int, PointSeen> best;  // 지금 점마다 깊이를 가장 잘 아는 것 하나
      for (int round = 0; round < 2; ++round) {
        best.clear();
        for (const auto& other : candidates) {
          std::vector<PointSeen> more;
          for (const auto& pair : other.pairs) more.push_back(seen(*other.key, pair));
          visual::Pose still = camera_from_world;
          solve_pose(more, still, focal, {1e-9, 1e-9}, &errors);  // 자세를 붙들고 오차만 잰다
          for (std::size_t i = 0; i < more.size(); ++i) {
            const auto at = best.find(other.pairs[i].first);
            if (errors[i] < pixels((round == 0 ? 3.0 : 1.0) * kOutlier) && (at == best.end() || more[i].sigma / more[i].rho < at->second.sigma / at->second.rho)) best.insert_or_assign(other.pairs[i].first, more[i]);
          }
        }
        points.clear();
        for (const auto& [i, p] : best) points.push_back(p);
        if (points.size() < 20) break;
        solve_pose(points, camera_from_world, focal, {}, &errors);
      }
      if (points.size() < 20 || std::count_if(errors.begin(), errors.end(), [&](double e) { return e < pixels(kOutlier); }) * 3 < 2 * static_cast<std::ptrdiff_t>(errors.size())) continue;
      resume(pyramid, stamp, inverse(camera_from_world), best, px, bearing);
      return true;
    }
    return false;
  }

  // 알아본 자리에서 이어 간다: 지금 장 하나로 창을 새로 열고, 알아본 점들의 깊이 (지도에서 아는 것) 를 붙든다
  void resume(const Pyramid& pyramid, double stamp, const visual::Pose& camera_now, const std::map<int, PointSeen>& known, const std::vector<V2>& px, const std::vector<V2>& bearing) {
    window.clear();
    WindowFrame now;
    now.id = next_frame++, now.time = stamp, now.state.pose = camera_now * inverse(window.body_from_camera);
    now.state.bg = last_state.bg, now.state.ba = last_state.ba;
    window.frames.push_back(now);
    remember_history(window.frames.front());
    const visual::Pose camera_from_world = inverse(camera_now);
    features.clear();
    for (const auto& [i, p] : known) {
      const double depth = (camera_from_world * (p.from + (1.0 / p.rho) * p.ray))[2];
      if (depth <= 0.0) continue;
      Landmark l;
      l.anchor = now.id, l.bearing = bearing[i], l.rho = l.held = 1.0 / depth, l.known = true;
      window.landmarks[next_feature] = l;
      features.push_back({next_feature, Patch(pyramid, px[i]), px[i], kNoAffine, bearing[i], 0});
      ++next_feature;
    }
    if (window.inertial) {
      std::array<double, 81> information{};
      for (int i = 0; i < 3; ++i) information[i * 10] = 1.0, information[(3 + i) * 10] = 1.0 / (0.01 * 0.01), information[(6 + i) * 10] = 1.0 / (0.1 * 0.1);
      window.anchor_inertial(information);
    } else {
      window.anchor_gauge();
    }
    take_key(pyramid, now.id);
    key_points = static_cast<int>(features.size());
    pending = Preintegration(last_state.bg, last_state.ba);
    previous_camera = camera_now, moved = {};
    blind_since = -1.0;
    state = State::tracking;
    ++stats.relocalized;
  }

  void emit(double stamp) {
    const visual::Pose base = previous_camera * inverse(base_from_camera);
    if (last_output && stamp > last_output->first && stamp - last_output->first < kImageGap) {
      const double inverse_dt = 1.0 / (stamp - last_output->first);
      const V3 v = inverse_dt * (t(base.r) * (base.p - last_output->second.p)), w = inverse_dt * log_so3(t(last_output->second.r) * base.r);
      output_velocity = {v[0], v[1], v[2], w[0], w[1], w[2]};
    } else {
      output_velocity = {};
    }
    last_output = {stamp, base};
    output = to_public(base);
  }

  bool add_image(double stamp, const std::uint8_t* gray, int width, int height, int stride) {
    if (width != camera.width || height != camera.height) return false;
    if (last_stamp >= 0.0 && !(stamp > last_stamp)) return false;
    Pyramid pyramid = make_pyramid(gray, width, height, stride);
    const bool first = last_stamp < 0.0, gap = !first && stamp - last_stamp > kImageGap;
    bool ok = false;
    if (first) {
      start_camera = base_from_camera;
      restart(pyramid, stamp);
    } else {
      if (gap && state == State::tracking) lose(stamp);
      if (options.imu_fusion && state != State::lost) imu_arrived = integrate(pending, last_stamp, stamp);
      if (state == State::starting) {
        if (gap) {
          restart(pyramid, stamp);
        } else {
          const bool gyro = options.imu_fusion && !pending.broken && pending.dt > 0.0;
          const M3 now = gyro ? t(body_from_camera.r) * t(pending.r) * body_from_camera.r : kIdentity;  // 기준 장 → 지금
          track(pyramid, gyro ? now * t(since_reference) : rotation_of_images(last_pyramid, pyramid, {camera.fx, camera.fy, camera.cx, camera.cy}, kIdentity));
          since_reference = now;
          ok = try_start(pyramid, stamp);
          if (ok) key_points = static_cast<int>(features.size());
          if (reference_stamp == stamp) since_reference = kIdentity;
        }
      } else if (state == State::tracking) {
        ok = step(pyramid, stamp);
      }
      if (state == State::lost) {
        if (options.imu_fusion) {  // 못 보는 동안에도 방향은 자이로로 잇는다
          Preintegration blind(last_state.bg, last_state.ba);
          integrate(blind, last_stamp, stamp);
          previous_camera.r = orthonormal(previous_camera.r * (t(body_from_camera.r) * (blind.r * body_from_camera.r)));
        } else {  // 영상만: 그림이 겹치는 만큼
          previous_camera.r = orthonormal(previous_camera.r * t(rotation_of_images(last_pyramid, pyramid, {camera.fx, camera.fy, camera.cx, camera.cy}, kIdentity)));
        }
        if (relocalize(pyramid, stamp)) {
          ok = true;
        } else if (stamp - lost_at > kGiveUp) {
          ++stats.restarts;
          start_camera = previous_camera, start_depth = 1.0 / std::clamp(window.mean_rho, 1e-3, 1e3);  // 크기가 끝없이 흘러 수가 넘치지 않게
          if (uses_floor()) start_camera.p[2] = base_from_camera.p[2];  // 바닥은 그대로다: 처음 높이로 들고 있다고 본다
          state = State::starting;
          since_reference = kIdentity;
          restart(pyramid, stamp);
        }
      }
      if (ok) emit(stamp);
    }
    last_stamp = stamp;
    last_pyramid = std::move(pyramid);
    while (imu.size() > 2 && imu[1].time < stamp) imu.pop_front();
    return ok;
  }
  M3 since_reference = kIdentity;
  Pyramid last_pyramid;
};

VisualOdometry::Impl::BodyState VisualOdometry::Impl::propagate(const WindowFrame& key, const Preintegration& pre) const {
  const BodyState& s = key.state;
  const auto d = pre.corrected(s.bg, s.ba);
  const V3 g{0, 0, -window.options.gravity};
  BodyState out = s;
  out.pose.r = s.pose.r * d.r;
  if (window.inertial) {
    out.pose.p = s.pose.p + pre.dt * s.v + (0.5 * pre.dt * pre.dt) * g + s.pose.r * d.p;
    out.v = s.v + pre.dt * g + s.pose.r * d.v;
  }
  return out;
}

VisualOdometry::VisualOdometry(Options options) : impl_(std::make_unique<Impl>(options)) {
  if (options.window < 4 || options.max_features < 50) throw std::invalid_argument("VisualOdometry: window 는 4, max_features 는 50 보다 작을 수 없다");
}
VisualOdometry::~VisualOdometry() = default;

void VisualOdometry::set_camera(const Camera& camera) {
  impl_->camera = camera;
  impl_->focal = 0.5 * (camera.fx + camera.fy);
  impl_->window.options.focal = impl_->focal;
  impl_->window.options.pixel_noise = impl_->pixels(1.0);
}
void VisualOdometry::set_mount(const Pose& base_from_camera, const Pose& base_from_imu) {
  auto& s = *impl_;
  s.base_from_camera = from_public(base_from_camera);
  s.base_from_body = s.options.imu_fusion ? from_public(base_from_imu) : s.base_from_camera;
  s.body_from_camera = inverse(s.base_from_body) * s.base_from_camera;
  s.mounted = true;
}

void VisualOdometry::add_imu(double stamp, const std::array<double, 3>& gyro, const std::array<double, 3>& accel) {
  auto& s = *impl_;
  if (!s.options.imu_fusion || (!s.imu.empty() && !(stamp > s.imu.back().time))) return;
  s.imu.push_back({stamp, gyro, accel});
  if (s.imu.size() > 4000) s.imu.pop_front();
  if (s.rest_count < 100) {  // 손에 든 몸의 1 초 평균은 중력이다: 없으면 (Android linear acceleration 꼴) 크기도 위쪽도 찾을 수 없다
    s.rest_sum += norm(accel);
    if (++s.rest_count == 100) s.stats.gravity_missing = s.rest_sum / 100.0 < 4.0;
  }
}
bool VisualOdometry::add_image(double stamp, const std::uint8_t* gray, int width, int height, int stride) {
  return impl_->mounted && impl_->focal > 0.0 && !impl_->stats.gravity_missing && impl_->add_image(stamp, gray, width, height, stride);
}
void VisualOdometry::reset() {
  auto fresh = std::make_unique<Impl>(impl_->options);
  fresh->base_from_camera = impl_->base_from_camera, fresh->base_from_body = impl_->base_from_body, fresh->body_from_camera = impl_->body_from_camera, fresh->mounted = impl_->mounted;
  const Camera camera = impl_->camera;
  impl_ = std::move(fresh);
  if (camera.width > 0) set_camera(camera);
}

VisualOdometry::State VisualOdometry::state() const { return impl_->state; }
bool VisualOdometry::scale_known() const { return impl_->scale_known && !(impl_->uses_floor() && impl_->floor_doubted); }
const VisualOdometry::Pose& VisualOdometry::pose() const { return impl_->output; }
const std::array<double, 6>& VisualOdometry::velocity() const { return impl_->output_velocity; }
const VisualOdometry::Stats& VisualOdometry::stats() const { return impl_->stats; }
std::vector<VisualOdometry::Point> VisualOdometry::points() const {
  auto out = impl_->cloud;
  for (const auto& [id, l] : impl_->window.landmarks)
    if (l.known && l.seen.size() >= 2) {
      const V3 at = impl_->window.world(l);
      const auto gray = impl_->gray_of.find(id);
      out.push_back({{static_cast<float>(at[0]), static_cast<float>(at[1]), static_cast<float>(at[2])}, gray == impl_->gray_of.end() ? std::uint8_t{128} : gray->second});
    }
  return out;
}

}  // namespace srf_localization
