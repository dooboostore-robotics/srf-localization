#include "srf_localization/scan_matcher.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "srf_engine/math.hpp"

namespace srf_localization {

using namespace srf_engine;

namespace {

constexpr std::size_t kNeighbors = 6;      // points used for one surface normal (the point itself included)
constexpr double kNeighborSpan = 0.15;     // m, neighbors spread wider than this do not form one surface
constexpr double kFlatness = 0.2;          // smaller / larger eigenvalue below this = the neighbors form a line
constexpr std::size_t kMinLinePoints = 20;
constexpr std::size_t kMinPairs = 10;
constexpr int kCoarseIterations = 4;

struct LinePoint {
  double x, y;    // point on the surface
  double nx, ny;  // unit normal of the surface
};

struct Pair {
  double distance2;
  std::size_t current;
  std::size_t reference;
};

double squared_distance(double ax, double ay, double bx, double by) {
  return (ax - bx) * (ax - bx) + (ay - by) * (ay - by);
}

// Reference points whose neighbors form a straight line, with the normal of that line.
std::vector<LinePoint> line_points(const std::vector<msgs::Point>& points) {
  std::vector<LinePoint> lines;
  lines.reserve(points.size());
  std::vector<std::pair<double, std::size_t>> order(points.size());
  for (const auto& p : points) {
    for (std::size_t i = 0; i < points.size(); ++i)
      order[i] = {squared_distance(p.x, p.y, points[i].x, points[i].y), i};
    std::partial_sort(order.begin(), order.begin() + kNeighbors, order.end());
    if (order[kNeighbors - 1].first > kNeighborSpan * kNeighborSpan) continue;
    double mx = 0.0, my = 0.0;
    for (std::size_t k = 0; k < kNeighbors; ++k) mx += points[order[k].second].x, my += points[order[k].second].y;
    mx /= kNeighbors, my /= kNeighbors;
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (std::size_t k = 0; k < kNeighbors; ++k) {
      const double dx = points[order[k].second].x - mx, dy = points[order[k].second].y - my;
      sxx += dx * dx, sxy += dx * dy, syy += dy * dy;
    }
    const double mean = (sxx + syy) / 2.0, spread = std::hypot((sxx - syy) / 2.0, sxy);
    if (mean - spread >= kFlatness * (mean + spread)) continue;
    const double along = 0.5 * std::atan2(2.0 * sxy, sxx - syy);  // direction of the larger eigenvalue
    lines.push_back({p.x, p.y, -std::sin(along), std::cos(along)});
  }
  return lines;
}

// Solves the symmetric 3x3 system a * x = b. Directions the scan says nothing about (a corridor) get almost no step.
std::array<double, 3> solve(std::array<std::array<double, 3>, 3> a, std::array<double, 3> b) {
  const double damping = 1e-9 * (a[0][0] + a[1][1] + a[2][2]) + 1e-12;
  for (int i = 0; i < 3; ++i) a[i][i] += damping;
  for (int i = 0; i < 3; ++i) {
    for (int row = i + 1; row < 3; ++row) {
      const double factor = a[row][i] / a[i][i];
      for (int column = i; column < 3; ++column) a[row][column] -= factor * a[i][column];
      b[row] -= factor * b[i];
    }
  }
  std::array<double, 3> x{};
  for (int i = 2; i >= 0; --i) {
    double sum = b[i];
    for (int column = i + 1; column < 3; ++column) sum -= a[i][column] * x[column];
    x[i] = sum / a[i][i];
  }
  return x;
}

}  // namespace

std::vector<msgs::Point> scan_to_points(const msgs::LaserScan& scan, const msgs::Transform& sensor, double min_range,
                                        double max_range, std::size_t max_points) {
  std::vector<msgs::Point> points;
  points.reserve(scan.ranges.size());
  const double yaw = math::yaw_of(sensor.rotation);
  const double low = std::max(min_range, scan.range_min);
  double high = max_range > 0.0 ? max_range : std::numeric_limits<double>::infinity();
  if (scan.range_max > 0.0) high = std::min(high, scan.range_max);
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < low || range > high) continue;
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment + yaw;
    points.push_back(
        {sensor.translation.x + range * std::cos(angle), sensor.translation.y + range * std::sin(angle), 0.0});
  }
  if (max_points < 2 || points.size() <= max_points) return points;
  std::vector<msgs::Point> kept;
  kept.reserve(max_points);
  for (std::size_t i = 0; i < max_points; ++i) kept.push_back(points[i * (points.size() - 1) / (max_points - 1)]);
  return kept;
}

ScanMatch match_scans(const std::vector<msgs::Point>& reference, const std::vector<msgs::Point>& current,
                      const msgs::Pose2D& guess, const ScanMatcherOptions& options) {
  ScanMatch match{guess, std::numeric_limits<double>::infinity(), 0.0};
  if (reference.size() < kMinLinePoints || current.size() < kMinLinePoints) return match;
  const auto lines = line_points(reference);
  if (lines.size() < kMinLinePoints) return match;

  msgs::Pose2D pose = guess;
  std::vector<msgs::Point> moved(current.size());
  const auto move_points = [&] {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    for (std::size_t i = 0; i < current.size(); ++i)
      moved[i] = {c * current[i].x - s * current[i].y + pose.x, s * current[i].x + c * current[i].y + pose.y, 0.0};
  };
  std::vector<Pair> pairs;
  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    move_points();
    const double limit = iteration < kCoarseIterations ? std::max(options.pair_distance, options.coarse_pair_distance)
                                                       : options.pair_distance;
    pairs.clear();
    for (std::size_t i = 0; i < moved.size(); ++i) {
      Pair best{std::numeric_limits<double>::infinity(), i, 0};
      for (std::size_t j = 0; j < lines.size(); ++j) {
        const double d2 = squared_distance(moved[i].x, moved[i].y, lines[j].x, lines[j].y);
        if (d2 < best.distance2) best.distance2 = d2, best.reference = j;
      }
      if (best.distance2 < limit * limit) pairs.push_back(best);
    }
    if (pairs.size() < kMinPairs) return match;
    const std::size_t keep =
        std::max(kMinPairs, static_cast<std::size_t>(static_cast<double>(pairs.size()) * options.trim));
    std::nth_element(pairs.begin(), pairs.begin() + static_cast<std::ptrdiff_t>(keep) - 1, pairs.end(),
                     [](const Pair& a, const Pair& b) { return a.distance2 < b.distance2; });

    std::array<std::array<double, 3>, 3> a{};
    std::array<double, 3> b{};
    for (std::size_t k = 0; k < keep; ++k) {
      const auto& p = moved[pairs[k].current];
      const auto& q = lines[pairs[k].reference];
      const double residual = (p.x - q.x) * q.nx + (p.y - q.y) * q.ny;
      const std::array<double, 3> row{q.nx, q.ny, (p.x - pose.x) * q.ny - (p.y - pose.y) * q.nx};
      for (int r = 0; r < 3; ++r) {
        for (int column = 0; column < 3; ++column) a[r][column] += row[r] * row[column];
        b[r] -= row[r] * residual;
      }
    }
    const auto step = solve(a, b);
    pose.x += step[0], pose.y += step[1], pose.theta += step[2];
    if (std::max({std::abs(step[0]), std::abs(step[1]), std::abs(step[2])}) < 1e-6) break;
  }

  move_points();
  std::vector<double> distances2;
  for (const auto& p : moved) {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& q : reference) best = std::min(best, squared_distance(p.x, p.y, q.x, q.y));
    if (best < options.pair_distance * options.pair_distance) distances2.push_back(best);
  }
  match.delta = pose;
  match.overlap = static_cast<double>(distances2.size()) / static_cast<double>(moved.size());
  if (distances2.empty()) return match;
  std::sort(distances2.begin(), distances2.end());
  const std::size_t keep =
      std::max<std::size_t>(1, static_cast<std::size_t>(static_cast<double>(distances2.size()) * options.trim));
  double sum = 0.0;
  for (std::size_t i = 0; i < keep; ++i) sum += distances2[i];
  match.rms = std::sqrt(sum / static_cast<double>(keep));
  return match;
}

}  // namespace srf_localization
