// Copyright 2026 Şevval Eymen Nergiz.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "factory_security_robot/geometry.hpp"

using fsr::Point2D;

namespace
{
// Simulated 360° scan (1° steps, starting at -pi) of circular objects seen from (rx, ry)
// with heading ryaw. Returns points in the sensor frame, in scan order.
struct Circle {double x, y, r;};

std::vector<Point2D> scan_of(const std::vector<Circle> & objs, double rx, double ry, double ryaw)
{
  std::vector<Point2D> pts;
  for (int i = 0; i < 360; ++i) {
    const double a = -M_PI + i * M_PI / 180.0;
    const double wa = a + ryaw;
    double best = INFINITY;
    for (const auto & o : objs) {
      // ray/circle intersection
      const double dx = rx - o.x, dy = ry - o.y;
      const double b = dx * std::cos(wa) + dy * std::sin(wa);
      const double c = dx * dx + dy * dy - o.r * o.r;
      const double disc = b * b - c;
      if (disc >= 0) {
        const double t = -b - std::sqrt(disc);
        if (t > 0) {best = std::min(best, t);}
      }
    }
    if (std::isfinite(best)) {pts.push_back({best * std::cos(a), best * std::sin(a)});}
  }
  return pts;
}

std::vector<Point2D> centroids(const std::vector<fsr::Cluster> & cs)
{
  std::vector<Point2D> out;
  for (const auto & c : cs) {out.push_back(c.centroid);}
  return out;
}

Point2D to_fixed(const Point2D & p, double rx, double ry, double ryaw)
{
  return {rx + p.x * std::cos(ryaw) - p.y * std::sin(ryaw),
    ry + p.x * std::sin(ryaw) + p.y * std::cos(ryaw)};
}
}  // namespace

TEST(Clustering, SeparatesObjectsAndRejectsSmallOnes)
{
  fsr::ClusterParams p;
  p.min_points = 3;
  const auto cs = fsr::cluster_scan(
    scan_of({{2, 0, 0.3}, {0, 2, 0.3}, {-3, 0, 0.01}}, 0, 0, 0), p, true);
  ASSERT_EQ(cs.size(), 2u);   // the 1 cm post returns too few points
}

TEST(Clustering, RejectsWallsLongerThanMaxDiameter)
{
  std::vector<Point2D> wall;
  for (int i = 0; i <= 50; ++i) {wall.push_back({2.0, -2.5 + i * 0.1});}
  fsr::ClusterParams p;
  EXPECT_TRUE(fsr::cluster_scan(wall, p, false).empty());
  p.max_diameter = 10.0;
  EXPECT_EQ(fsr::cluster_scan(wall, p, false).size(), 1u);
}

TEST(Clustering, ObjectBehindRobotIsNotSplitAtTheScanSeam)
{
  // A scan starting at -pi puts an object directly behind the robot at both ends of the scan.
  fsr::ClusterParams p;
  p.min_points = 3;
  const auto pts = scan_of({{-2, 0, 0.3}}, 0, 0, 0);
  EXPECT_EQ(fsr::cluster_scan(pts, p, false).size(), 2u);   // old behaviour
  const auto cs = fsr::cluster_scan(pts, p, true);
  ASSERT_EQ(cs.size(), 1u);
  EXPECT_NEAR(cs[0].centroid.x, -1.75, 0.1);
  EXPECT_NEAR(cs[0].centroid.y, 0.0, 0.05);
}

// Regression for the ego-motion bug. The robot patrols at 0.4 m/s, turning at 0.3 rad/s, past
// a static pillar; the 1° LiDAR runs at 10 Hz and the "dynamic" threshold is 0.22 m/s.
TEST(Speeds, StaticObstacleStaysStaticWhileTheRobotDrives)
{
  fsr::ClusterParams p;
  p.min_points = 3;
  const Circle pillar{3.0, 1.0, 0.25};
  const double dt = 0.1, thresh = 0.22;

  fsr::CentroidTracker tracker;
  std::vector<Point2D> prev_sensor;
  double worst_old = 0.0, worst_new = 0.0;
  for (int k = 0; k < 20; ++k) {
    const double t = k * dt, rx = 0.4 * t, ryaw = 0.3 * t;
    const auto c = centroids(fsr::cluster_scan(scan_of({pillar}, rx, 0, ryaw), p, true));
    ASSERT_EQ(c.size(), 1u);
    if (!prev_sensor.empty()) {   // old code: frame-to-frame, sensor frame
      worst_old = std::max(worst_old, fsr::estimate_speeds(c, prev_sensor, dt, 0.85)[0]);
    }
    prev_sensor = c;
    worst_new = std::max(worst_new, tracker.update({to_fixed(c[0], rx, 0, ryaw)}, t)[0]);
  }
  EXPECT_GT(worst_old, thresh);   // the false alarm
  EXPECT_LT(worst_new, 0.5 * thresh);
  EXPECT_EQ(tracker.track_count(), 1u);
}

TEST(Speeds, WalkingPersonIsDetectedWhileTheRobotDrives)
{
  fsr::ClusterParams p;
  p.min_points = 3;
  fsr::CentroidTracker tracker;
  double last = 0.0;
  for (int k = 0; k < 20; ++k) {
    const double t = k * 0.1, rx = 0.4 * t;
    const Circle person{4.0, -1.0 + 1.0 * t, 0.2};   // walks across at 1 m/s
    const auto c = centroids(fsr::cluster_scan(scan_of({person}, rx, 0, 0), p, true));
    ASSERT_EQ(c.size(), 1u);
    last = tracker.update({to_fixed(c[0], rx, 0, 0)}, t)[0];
  }
  EXPECT_NEAR(last, 1.0, 0.15);
}

TEST(Speeds, MovingObstacleSpeedIsMeasured)
{
  const auto v = fsr::estimate_speeds({{1.3, 0}}, {{1.0, 0}}, 0.5, 0.85);
  EXPECT_NEAR(v[0], 0.6, 1e-9);
}

TEST(Speeds, AssociationIsOneToOne)
{
  // Two current clusters near one previous cluster: only the closer one inherits it.
  const auto v = fsr::estimate_speeds({{1.0, 0}, {1.2, 0}}, {{1.05, 0}}, 0.1, 0.85);
  EXPECT_NEAR(v[0], 0.5, 1e-9);
  EXPECT_EQ(v[1], 0.0);
}

TEST(Speeds, NoSpeedUntilTheWindowIsFilled)
{
  fsr::CentroidTracker tracker;
  EXPECT_EQ(tracker.update({{0, 0}}, 0.0)[0], 0.0);
  EXPECT_EQ(tracker.update({{0.1, 0}}, 0.1)[0], 0.0);    // span 0.1 s < 0.3 s
  EXPECT_NEAR(tracker.update({{0.4, 0}}, 0.4)[0], 1.0, 1e-9);
  EXPECT_EQ(tracker.update({{9, 9}}, 2.0)[0], 0.0);      // old track dropped, new one started
  EXPECT_EQ(tracker.track_count(), 1u);
}

TEST(Speeds, InvalidDtYieldsNoSpeeds)
{
  EXPECT_TRUE(fsr::estimate_speeds({{1, 0}}, {{1, 0}}, 0.0, 1.0).empty());
}

TEST(ArcClearance, StraightCorridorIsClear)
{
  std::vector<Point2D> walls;
  for (double x = 0; x < 5; x += 0.1) {walls.push_back({x, 1.0}); walls.push_back({x, -1.0});}
  double min_c = 0;
  EXPECT_DOUBLE_EQ(fsr::arc_clearance(walls, 0.0, 1.0, 3.5, 0.44, 0.14, min_c), 3.5);
  EXPECT_NEAR(min_c, 1.0, 0.01);
}

TEST(ArcClearance, ObstacleAheadStopsTheRollout)
{
  double min_c = 0;
  const double d = fsr::arc_clearance({{2.0, 0.0}}, 0.0, 1.0, 3.5, 0.44, 0.14, min_c);
  EXPECT_NEAR(d, 2.0 - 0.44, 0.15);
  // Reversing away from it is free.
  EXPECT_DOUBLE_EQ(fsr::arc_clearance({{2.0, 0.0}}, 0.0, -1.0, 2.0, 0.44, 0.14, min_c), 2.0);
}

TEST(ArcClearance, TurningArcAvoidsObstacleAhead)
{
  double min_c = 0;
  const double straight = fsr::arc_clearance({{1.5, 0.0}}, 0.0, 1.0, 3.5, 0.44, 0.14, min_c);
  const double left = fsr::arc_clearance({{1.5, 0.0}}, 0.95, 1.0, 3.5, 0.44, 0.14, min_c);
  EXPECT_GT(left, straight);
}
