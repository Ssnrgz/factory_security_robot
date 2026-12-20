// Copyright 2026 Şevval Eymen Nergiz.
#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "factory_security_robot/anomaly.hpp"

using fsr::AnomalyKind;
using fsr::AnomalyRegistry;
using fsr::MapDistanceField;
using fsr::Point2D;

namespace
{
// 10 m x 6 m map at 0.1 m, origin (0, 0): free, a wall along y = 3 m, and an unknown
// strip at x >= 9 m.
MapDistanceField corridor_map()
{
  const int w = 100, h = 60;
  std::vector<int8_t> data(w * h, 0);
  for (int x = 0; x < w; ++x) {
    data[30 * w + x] = 100;
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 90; x < w; ++x) {
      data[y * w + x] = -1;
    }
  }
  return MapDistanceField(data, w, h, 0.1, 0.0, 0.0, 50);
}

std::vector<Point2D> ring(double cx, double cy, double r, int n = 12)
{
  std::vector<Point2D> pts;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * M_PI * i / n;
    pts.push_back({cx + r * std::cos(a), cy + r * std::sin(a)});
  }
  return pts;
}

AnomalyRegistry::Params params()
{
  AnomalyRegistry::Params p;
  p.merge_radius = 0.8;
  p.confirm_hits = 3;
  p.candidate_timeout_sec = 1.5;
  p.rephoto_closer_ratio = 0.6;
  p.moving_photo_cooldown_sec = 5.0;
  return p;
}
}  // namespace

// --- map comparison ---------------------------------------------------------------------------

TEST(MapDistanceField, MeasuresDistanceToTheNearestOccupiedCell)
{
  const auto m = corridor_map();
  ASSERT_TRUE(m.valid());
  EXPECT_NEAR(*m.distance({5.0, 1.05}), 1.95, 0.11);
  EXPECT_NEAR(*m.distance({5.0, 3.05}), 0.0, 1e-6);
  EXPECT_FALSE(m.distance({9.5, 1.0}).has_value()) << "unknown space";
  EXPECT_FALSE(m.distance({-1.0, 1.0}).has_value()) << "outside the map";
}

TEST(MapDistanceField, NewBoxInTheAisleIsUnmapped)
{
  const auto m = corridor_map();
  EXPECT_DOUBLE_EQ(m.unmapped_fraction(ring(5.0, 1.5, 0.3), 0.3), 1.0);
}

TEST(MapDistanceField, WallSeenWithLocalisationErrorIsStillMapped)
{
  // The wall at y = 3.0 seen ~0.2 m off because of AMCL error.
  std::vector<Point2D> wall;
  for (double x = 4.0; x <= 5.0; x += 0.05) {
    wall.push_back({x, 2.85});
  }
  EXPECT_DOUBLE_EQ(corridor_map().unmapped_fraction(wall, 0.3), 0.0);
}

TEST(MapDistanceField, ToleranceGrowsWithRange)
{
  // A shelf post at y = 3.0 seen 6 m away with a 3 degree heading error lands ~0.3 m off.
  const auto m = corridor_map();
  const std::vector<Point2D> post{{5.0, 2.62}, {5.05, 2.62}, {5.1, 2.62}};
  EXPECT_DOUBLE_EQ(m.unmapped_fraction(post, 0.3), 1.0) << "fixed tolerance: false alarm";
  EXPECT_DOUBLE_EQ(m.unmapped_fraction(post, {-1.0, 2.6}, 0.3, 0.04), 0.0);
  // The same ~0.4 m gap right in front of the robot is still a new object.
  EXPECT_DOUBLE_EQ(m.unmapped_fraction(post, {4.0, 2.6}, 0.3, 0.04), 1.0);
}

TEST(MapDistanceField, ObjectInUnknownSpaceIsNotClaimed)
{
  EXPECT_DOUBLE_EQ(corridor_map().unmapped_fraction(ring(9.5, 1.5, 0.3), 0.3), 0.0);
}

TEST(MapDistanceField, RejectsMalformedGrid)
{
  EXPECT_FALSE(MapDistanceField(std::vector<int8_t>(10, 0), 4, 4, 0.1, 0, 0, 50).valid());
}

// --- registry -----------------------------------------------------------------------------------

TEST(AnomalyRegistry, NeedsSeveralScansBeforeAnObjectBecomesAnAnomaly)
{
  AnomalyRegistry reg(params());
  EXPECT_FALSE(reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.0));
  EXPECT_FALSE(reg.observe(AnomalyKind::kUnmapped, {2.05, 1.0}, 3.0, 0.1));
  const auto id = reg.observe(AnomalyKind::kUnmapped, {2.0, 1.05}, 3.0, 0.2);
  ASSERT_TRUE(id);
  EXPECT_EQ(reg.anomalies().size(), 1u);
  EXPECT_NEAR(reg.anomalies()[0].position.x, 2.017, 0.01);
}

TEST(AnomalyRegistry, TheSameScanIsCountedOnce)
{
  AnomalyRegistry reg(params());
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.0));
  }
  EXPECT_TRUE(reg.anomalies().empty());
}

TEST(AnomalyRegistry, ShortGlitchIsForgotten)
{
  AnomalyRegistry reg(params());
  reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.0);
  reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.1);
  // seen again only after the candidate timed out: starts from scratch
  EXPECT_FALSE(reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 5.0));
  EXPECT_TRUE(reg.anomalies().empty());
}

TEST(AnomalyRegistry, ObjectIsPhotographedOnceNotEveryScanOrLap)
{
  AnomalyRegistry reg(params());
  std::optional<int> id;
  for (int i = 0; i < 3; ++i) {
    id = reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 4.0, 0.1 * i);
  }
  ASSERT_TRUE(id);
  EXPECT_TRUE(reg.wants_photo(*id, 4.0, 0.3));
  reg.photo_taken(*id, 4.0, 0.3);
  EXPECT_FALSE(reg.wants_photo(*id, 3.8, 0.4));

  // Next lap, ten minutes later, from a slightly different spot: same anomaly, no photo.
  const auto again = reg.observe(AnomalyKind::kUnmapped, {2.3, 1.2}, 3.5, 600.0);
  ASSERT_TRUE(again);
  EXPECT_EQ(*again, *id);
  EXPECT_EQ(reg.anomalies().size(), 1u);
  EXPECT_FALSE(reg.wants_photo(*id, 3.5, 600.0));
  EXPECT_GT(reg.find(*id)->sightings, 3);
}

TEST(AnomalyRegistry, PhotographsAgainWhenMuchCloser)
{
  AnomalyRegistry reg(params());
  std::optional<int> id;
  for (int i = 0; i < 3; ++i) {
    id = reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 5.0, 0.1 * i);
  }
  reg.photo_taken(*id, 5.0, 0.2);
  EXPECT_FALSE(reg.wants_photo(*id, 3.5, 1.0));
  EXPECT_TRUE(reg.wants_photo(*id, 2.5, 1.5));
}

TEST(AnomalyRegistry, OptionalPeriodicRephoto)
{
  auto p = params();
  p.rephoto_after_sec = 300.0;
  AnomalyRegistry reg(p);
  std::optional<int> id;
  for (int i = 0; i < 3; ++i) {
    id = reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.1 * i);
  }
  reg.photo_taken(*id, 3.0, 0.2);
  EXPECT_FALSE(reg.wants_photo(*id, 3.0, 200.0));
  EXPECT_TRUE(reg.wants_photo(*id, 3.0, 301.0));
}

TEST(AnomalyRegistry, KindsAreConfirmedSeparately)
{
  AnomalyRegistry reg(params());
  reg.observe(AnomalyKind::kMoving, {2.0, 1.0}, 3.0, 0.0);
  reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.1);
  reg.observe(AnomalyKind::kMoving, {2.0, 1.0}, 3.0, 0.2);
  EXPECT_TRUE(reg.anomalies().empty()) << "two hits of each kind are not three of one";
}

TEST(AnomalyRegistry, SeparateObjectsGetSeparateIds)
{
  AnomalyRegistry reg(params());
  for (int i = 0; i < 3; ++i) {
    reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.1 * i);
    reg.observe(AnomalyKind::kUnmapped, {4.0, 1.0}, 3.0, 0.1 * i);
  }
  ASSERT_EQ(reg.anomalies().size(), 2u);
  EXPECT_NE(reg.anomalies()[0].id, reg.anomalies()[1].id);
}

TEST(AnomalyRegistry, MovingObjectIsFollowedAndPhotosAreRateLimited)
{
  AnomalyRegistry reg(params());
  // A person walking at 1 m/s, scanned at 10 Hz: confirmed after three scans and followed.
  EXPECT_FALSE(reg.observe(AnomalyKind::kMoving, {1.0, 0.0}, 3.0, 0.0));
  EXPECT_FALSE(reg.observe(AnomalyKind::kMoving, {1.1, 0.0}, 3.0, 0.1));
  const auto a = reg.observe(AnomalyKind::kMoving, {1.2, 0.0}, 3.0, 0.2);
  ASSERT_TRUE(a);
  EXPECT_NEAR(reg.find(*a)->position.x, 1.2, 1e-9) << "moving: latest position, not the mean";
  const auto a2 = reg.observe(AnomalyKind::kMoving, {1.3, 0.0}, 3.0, 0.3);
  EXPECT_EQ(*a2, *a);
  EXPECT_NEAR(reg.find(*a)->position.x, 1.3, 1e-9);
  EXPECT_TRUE(reg.wants_photo(*a, 3.0, 0.1));
  reg.photo_taken(*a, 3.0, 0.1);
  EXPECT_FALSE(reg.wants_photo(*a, 1.0, 0.2)) << "a moving object is photographed once";

  // Another person 2 s later: still inside the cooldown.
  std::optional<int> b;
  for (int i = 0; i < 3; ++i) {
    b = reg.observe(AnomalyKind::kMoving, {5.0, 3.0}, 3.0, 1.8 + 0.1 * i);
  }
  ASSERT_TRUE(b);
  EXPECT_NE(*b, *a);
  EXPECT_FALSE(reg.wants_photo(*b, 3.0, 2.0));
  EXPECT_TRUE(reg.wants_photo(*b, 3.0, 5.2));
}

TEST(AnomalyRegistry, MovingSightingOnAKnownBoxCountsForTheBox)
{
  AnomalyRegistry reg(params());
  std::optional<int> box;
  for (int i = 0; i < 3; ++i) {
    box = reg.observe(AnomalyKind::kUnmapped, {2.0, 1.0}, 3.0, 0.1 * i);
  }
  ASSERT_TRUE(box);
  // Driving past, the box's visible face shifts its centroid: a few "moving" scans.
  for (int i = 0; i < 5; ++i) {
    const auto id = reg.observe(AnomalyKind::kMoving, {2.3, 1.1}, 3.0, 1.0 + 0.1 * i);
    ASSERT_TRUE(id);
    EXPECT_EQ(*id, *box);
  }
  EXPECT_EQ(reg.anomalies().size(), 1u) << "no second anomaly for the same box";
  // Something moving 2 m away is still a moving anomaly.
  std::optional<int> walker;
  for (int i = 0; i < 3; ++i) {
    walker = reg.observe(AnomalyKind::kMoving, {4.0 + 0.1 * i, 1.0}, 3.0, 2.0 + 0.1 * i);
  }
  ASSERT_TRUE(walker);
  EXPECT_EQ(reg.find(*walker)->kind, AnomalyKind::kMoving);
}

// --- scan matching --------------------------------------------------------------------------------

namespace
{
// 12 m x 8 m room at 0.05 m, origin (0, 0): outer walls, two rows of 10 cm shelf posts
// every 1 m (y = 2 and y = 6), and a short partition at x = 9 m, y = 3..5.
MapDistanceField warehouse_map()
{
  const double res = 0.05;
  const int w = 240, h = 160;
  std::vector<int8_t> data(w * h, 0);
  auto fill = [&](double x0, double y0, double x1, double y1) {
      for (int gy = static_cast<int>(y0 / res); gy < static_cast<int>(std::ceil(y1 / res)); ++gy) {
        for (int gx = static_cast<int>(x0 / res); gx < static_cast<int>(std::ceil(x1 / res)); ++gx) {
          if (gx >= 0 && gy >= 0 && gx < w && gy < h) {
            data[gy * w + gx] = 100;
          }
        }
      }
    };
  fill(0.0, 0.0, 12.0, 0.1);
  fill(0.0, 7.9, 12.0, 8.0);
  fill(0.0, 0.0, 0.1, 8.0);
  fill(11.9, 0.0, 12.0, 8.0);
  for (double x = 1.0; x < 11.0; x += 1.0) {
    fill(x, 2.0, x + 0.1, 2.1);
    fill(x, 6.0, x + 0.1, 6.1);
  }
  fill(9.0, 3.0, 9.1, 5.0);
  return MapDistanceField(data, w, h, res, 0.0, 0.0, 50);
}

// Simulated 360-degree scan (sensor frame) from `pose`, by ray marching the distance field.
std::vector<Point2D> simulate_scan(const MapDistanceField & map, const fsr::Pose2D & pose, int beams = 720)
{
  std::vector<Point2D> pts;
  for (int i = 0; i < beams; ++i) {
    const double a = -M_PI + 2.0 * M_PI * i / beams;
    double r = 0.2;
    while (r < 12.0) {
      const Point2D p = fsr::apply(pose, {r * std::cos(a), r * std::sin(a)});
      const auto d = map.distance(p);
      if (!d) {
        break;
      }
      if (*d < 0.03) {
        pts.push_back({r * std::cos(a), r * std::sin(a)});
        break;
      }
      r += std::max(0.01, *d * 0.8);
    }
  }
  return pts;
}
}  // namespace

TEST(Pose2D, ComposeAndInverse)
{
  const fsr::Pose2D a{1.0, 2.0, 0.5};
  const fsr::Pose2D b{0.3, -0.2, -0.2};
  const auto ab = fsr::compose(a, b);
  const auto p = fsr::apply(ab, {1.0, 0.0});
  const auto q = fsr::apply(a, fsr::apply(b, {1.0, 0.0}));
  EXPECT_NEAR(p.x, q.x, 1e-9);
  EXPECT_NEAR(p.y, q.y, 1e-9);
  const auto id = fsr::compose(a, fsr::inverse(a));
  EXPECT_NEAR(id.x, 0.0, 1e-9);
  EXPECT_NEAR(id.y, 0.0, 1e-9);
  EXPECT_NEAR(id.yaw, 0.0, 1e-9);
}

TEST(ScanMatcher, RecoversAmclErrorSoShelfPostsStayMapped)
{
  const auto map = warehouse_map();
  const fsr::Pose2D truth{4.3, 4.1, 0.3};
  const auto scan = simulate_scan(map, truth);
  ASSERT_GT(scan.size(), 500u);

  // Localisation is 0.25 m and 3 degrees off: posts 4 m away land ~0.4 m from the map.
  const fsr::Pose2D amcl{truth.x + 0.18, truth.y - 0.17, truth.yaw + 0.05};
  const fsr::ScanMatcher matcher;
  const auto fit = matcher.match(map, scan, amcl);
  EXPECT_NEAR(fit.pose.x, truth.x, 0.04);
  EXPECT_NEAR(fit.pose.y, truth.y, 0.04);
  EXPECT_NEAR(fit.pose.yaw, truth.yaw, 0.01);
  EXPECT_LT(fit.initial_inlier_fraction, 0.6);
  EXPECT_GT(fit.inlier_fraction, 0.9);

  // With the corrected pose no post is "unmapped"; with the AMCL pose some are.
  std::vector<Point2D> far_posts_amcl, far_posts_fit;
  for (const auto & p : scan) {
    if (std::hypot(p.x, p.y) > 3.0 && std::hypot(p.x, p.y) < 4.5) {
      far_posts_amcl.push_back(fsr::apply(amcl, p));
      far_posts_fit.push_back(fsr::apply(fit.pose, p));
    }
  }
  ASSERT_FALSE(far_posts_fit.empty());
  EXPECT_GT(map.unmapped_fraction(far_posts_amcl, 0.2), 0.3);
  EXPECT_LT(map.unmapped_fraction(far_posts_fit, 0.2), 0.02);
}

TEST(ScanMatcher, NewObjectDoesNotPullTheFitAndStaysUnmapped)
{
  const auto map = warehouse_map();
  const fsr::Pose2D truth{6.0, 4.0, 0.0};
  auto scan = simulate_scan(map, truth);
  // A 0.5 m box 1.5 m ahead (not on the map) hides part of the scene.
  std::vector<Point2D> box;
  for (double y = -0.25; y <= 0.25; y += 0.02) {
    box.push_back({1.5, y});
  }
  scan.insert(scan.end(), box.begin(), box.end());

  const fsr::ScanMatcher matcher;
  const auto fit = matcher.match(map, scan, {truth.x - 0.1, truth.y + 0.1, -0.02});
  EXPECT_NEAR(fit.pose.x, truth.x, 0.04);
  EXPECT_NEAR(fit.pose.y, truth.y, 0.04);
  std::vector<Point2D> box_map;
  for (const auto & p : box) {
    box_map.push_back(fsr::apply(fit.pose, p));
  }
  EXPECT_GT(map.unmapped_fraction(box_map, 0.3), 0.9);
}

TEST(ScanMatcher, KeepsTheGuessWhenItIsRight)
{
  const auto map = warehouse_map();
  const fsr::Pose2D truth{3.5, 4.0, -1.0};
  const auto fit = fsr::ScanMatcher().match(map, simulate_scan(map, truth), truth);
  EXPECT_NEAR(fit.pose.x, truth.x, 0.02);
  EXPECT_NEAR(fit.pose.y, truth.y, 0.02);
  EXPECT_NEAR(fit.pose.yaw, truth.yaw, 0.005);
}

TEST(ScanMatcher, ALostRobotDoesNotFitTheMap)
{
  const auto map = warehouse_map();
  const fsr::Pose2D truth{6.0, 4.0, 0.0};
  const auto scan = simulate_scan(map, truth);
  // Localisation believes the robot is 2 m away and turned: outside the search window.
  const auto fit = fsr::ScanMatcher().match(map, scan, {4.0, 3.2, 0.6});
  EXPECT_LT(fit.inlier_fraction, 0.6) << "the detector must not judge anomalies from this";
}

// --- camera & snapshots ---------------------------------------------------------------------------

TEST(Projection, PointsAheadLeftAndBehind)
{
  const fsr::Intrinsics k{381.4, 381.4, 320.5, 240.5, 640, 480};
  const auto centre = fsr::project_point(k, 3.0, 0.0, 0.0);
  ASSERT_TRUE(centre);
  EXPECT_NEAR(centre->x, 320.5, 1e-9);
  EXPECT_NEAR(centre->y, 240.5, 1e-9);
  EXPECT_LT(fsr::project_point(k, 3.0, 1.0, 0.0)->x, 320.5) << "+y (left) is left in the image";
  EXPECT_LT(fsr::project_point(k, 3.0, 0.0, 0.5)->y, 240.5) << "+z (up) is up in the image";
  EXPECT_FALSE(fsr::project_point(k, -1.0, 0.0, 0.0));
}

TEST(Snapshot, WritesImageAndOneJsonLinePerPhoto)
{
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("fsr_snap_" + std::to_string(::getpid()));
  fs::remove_all(dir);

  fsr::SnapshotRecord r;
  r.anomaly_id = 7;
  r.kind = AnomalyKind::kUnmapped;
  r.stamp = 12.5;
  r.wall_time = "2026-12-19T20:00:00";
  r.object_map = {1.25, -3.5};
  r.distance = 2.4;
  r.bearing_deg = -12.0;
  r.box = cv::Rect(100, 120, 80, 160);
  r.file = "anomaly_007_unmapped_1.jpg";
  const cv::Mat img(480, 640, CV_8UC3, cv::Scalar(90, 90, 90));
  ASSERT_TRUE(fsr::write_snapshot(dir.string(), fsr::annotate_snapshot(img, r), r));
  r.photo_index = 2;
  r.file = "anomaly_007_unmapped_2.jpg";
  ASSERT_TRUE(fsr::write_snapshot(dir.string(), fsr::annotate_snapshot(img, r), r));

  EXPECT_EQ(cv::imread((dir / "anomaly_007_unmapped_1.jpg").string()).size(), cv::Size(640, 480));
  std::ifstream log(dir / "anomalies.jsonl");
  std::string line;
  int lines = 0;
  while (std::getline(log, line)) {
    ++lines;
    EXPECT_NE(line.find("\"anomaly_id\": 7"), std::string::npos);
    EXPECT_NE(line.find("\"kind\": \"unmapped\""), std::string::npos);
    EXPECT_NE(line.find("\"object_map\": [1.250, -3.500]"), std::string::npos);
    EXPECT_NE(line.find("\"box\": [100, 120, 80, 160]"), std::string::npos);
  }
  EXPECT_EQ(lines, 2);
  fs::remove_all(dir);
}
