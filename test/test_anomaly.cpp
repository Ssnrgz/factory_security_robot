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
