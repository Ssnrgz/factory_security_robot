// Copyright 2026 Şevval Eymen Nergiz.
#include "factory_security_robot/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

namespace fsr
{
namespace
{
double dist(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

Cluster summarize(const std::vector<Point2D> & group)
{
  Cluster c;
  c.size = group.size();
  c.points = group;
  for (const auto & p : group) {
    c.centroid.x += p.x;
    c.centroid.y += p.y;
  }
  c.centroid.x /= static_cast<double>(group.size());
  c.centroid.y /= static_cast<double>(group.size());
  for (const auto & p : group) {
    c.radius = std::max(c.radius, dist(p, c.centroid));
  }
  return c;
}
}  // namespace

std::vector<Cluster> cluster_scan(
  const std::vector<Point2D> & points, const ClusterParams & p, bool full_circle)
{
  std::vector<std::vector<Point2D>> groups;
  for (const auto & pt : points) {
    if (groups.empty() || dist(pt, groups.back().back()) > p.tolerance) {
      groups.push_back({pt});
    } else {
      groups.back().push_back(pt);
    }
  }
  if (full_circle && groups.size() > 1 &&
    dist(groups.back().back(), groups.front().front()) <= p.tolerance)
  {
    groups.front().insert(groups.front().begin(), groups.back().begin(), groups.back().end());
    groups.pop_back();
  }

  std::vector<Cluster> out;
  for (const auto & g : groups) {
    if (g.size() < p.min_points) {
      continue;
    }
    Cluster c = summarize(g);
    if (2.0 * c.radius <= p.max_diameter) {
      out.push_back(c);
    }
  }
  return out;
}

std::vector<std::pair<std::size_t, std::size_t>> associate(
  const std::vector<Point2D> & current, const std::vector<Point2D> & previous,
  double max_assoc_distance)
{
  // Greedy global nearest neighbour: take the closest remaining pair each time.
  std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;
  for (std::size_t i = 0; i < current.size(); ++i) {
    for (std::size_t j = 0; j < previous.size(); ++j) {
      const double d = dist(current[i], previous[j]);
      if (d <= max_assoc_distance) {
        pairs.emplace_back(d, i, j);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());

  std::vector<std::pair<std::size_t, std::size_t>> out;
  std::vector<bool> used_cur(current.size(), false), used_prev(previous.size(), false);
  for (const auto & [d, i, j] : pairs) {
    (void)d;
    if (used_cur[i] || used_prev[j]) {
      continue;
    }
    used_cur[i] = used_prev[j] = true;
    out.emplace_back(i, j);
  }
  return out;
}

std::vector<double> estimate_speeds(
  const std::vector<Point2D> & current, const std::vector<Point2D> & previous,
  double dt, double max_assoc_distance)
{
  if (!(dt > 0.0)) {
    return {};
  }
  std::vector<double> speed(current.size(), 0.0);
  for (const auto & [i, j] : associate(current, previous, max_assoc_distance)) {
    speed[i] = dist(current[i], previous[j]) / dt;
  }
  return speed;
}

std::vector<double> CentroidTracker::update(const std::vector<Point2D> & centroids, double t)
{
  // Forget stale tracks.
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [&](const Track & tr) {return t - tr.history.back().t > p_.drop_after_sec;}),
    tracks_.end());

  std::vector<Point2D> last;
  for (const auto & tr : tracks_) {
    last.push_back(tr.history.back().p);
  }
  std::vector<int> track_of(centroids.size(), -1);
  for (const auto & [i, j] : associate(centroids, last, p_.max_assoc_distance)) {
    track_of[i] = static_cast<int>(j);
  }

  std::vector<double> speed(centroids.size(), 0.0);
  for (std::size_t i = 0; i < centroids.size(); ++i) {
    if (track_of[i] < 0) {
      tracks_.push_back(Track{{Sample{t, centroids[i]}}});
      continue;
    }
    auto & h = tracks_[static_cast<std::size_t>(track_of[i])].history;
    h.push_back({t, centroids[i]});
    while (h.size() > 2 && t - h[1].t >= p_.window_sec) {
      h.pop_front();   // keep the oldest sample that is still >= window_sec old
    }
    const double span = t - h.front().t;
    if (span >= p_.min_span_sec) {
      speed[i] = dist(centroids[i], h.front().p) / span;
    }
  }
  return speed;
}

double arc_clearance(
  const std::vector<Point2D> & points, double kappa, double dir, double max_dist,
  double safety_radius, double step, double & min_clearance)
{
  const int steps = static_cast<int>(max_dist / step);
  double x = 0.0, y = 0.0, theta = 0.0;
  min_clearance = std::numeric_limits<double>::infinity();

  for (int s = 1; s <= steps; ++s) {
    const double ds = dir * step;
    const double dtheta = ds * kappa;
    x += ds * std::cos(theta + 0.5 * dtheta);
    y += ds * std::sin(theta + 0.5 * dtheta);
    theta += dtheta;

    for (const auto & pt : points) {
      const double d = std::hypot(pt.x - x, pt.y - y);
      min_clearance = std::min(min_clearance, d);
      if (d < safety_radius) {
        return static_cast<double>(s - 1) * step;
      }
    }
  }
  return max_dist;
}

}  // namespace fsr
