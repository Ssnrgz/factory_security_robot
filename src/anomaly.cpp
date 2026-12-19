// Copyright 2026 Şevval Eymen Nergiz.
#include "factory_security_robot/anomaly.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace fsr
{
namespace
{
double dist(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::string json_escape(const std::string & s)
{
  std::string out;
  for (const char ch : s) {
    if (ch == '"' || ch == '\\') {
      out += '\\';
    }
    out += ch;
  }
  return out;
}
}  // namespace

// --- MapDistanceField ------------------------------------------------------------------------

MapDistanceField::MapDistanceField(
  const std::vector<int8_t> & data, int width, int height, double resolution,
  double origin_x, double origin_y, int occupied_thresh)
: resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y)
{
  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
    data.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
  {
    return;
  }
  cv::Mat not_occupied(height, width, CV_8U);
  unknown_ = cv::Mat(height, width, CV_8U);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int8_t v = data[static_cast<std::size_t>(y) * width + x];
      not_occupied.at<uint8_t>(y, x) = (v >= occupied_thresh) ? 0 : 1;
      unknown_.at<uint8_t>(y, x) = (v < 0) ? 1 : 0;
    }
  }
  // distance (in cells) of every non-zero pixel to the nearest zero (= occupied) pixel
  cv::distanceTransform(not_occupied, dist_, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  dist_ *= resolution;
}

std::optional<double> MapDistanceField::distance(const Point2D & p) const
{
  if (!valid()) {
    return std::nullopt;
  }
  const int gx = static_cast<int>(std::floor((p.x - origin_x_) / resolution_));
  const int gy = static_cast<int>(std::floor((p.y - origin_y_) / resolution_));
  if (gx < 0 || gy < 0 || gx >= dist_.cols || gy >= dist_.rows || unknown_.at<uint8_t>(gy, gx)) {
    return std::nullopt;
  }
  return static_cast<double>(dist_.at<float>(gy, gx));
}

double MapDistanceField::unmapped_fraction(
  const std::vector<Point2D> & points, double min_dist) const
{
  if (points.empty() || !valid()) {
    return 0.0;
  }
  std::size_t n = 0;
  for (const auto & p : points) {
    const auto d = distance(p);
    if (d && *d > min_dist) {
      ++n;
    }
  }
  return static_cast<double>(n) / static_cast<double>(points.size());
}

double MapDistanceField::unmapped_fraction(
  const std::vector<Point2D> & points, const Point2D & sensor, double min_dist,
  double per_metre) const
{
  if (points.empty() || !valid()) {
    return 0.0;
  }
  std::size_t n = 0;
  for (const auto & p : points) {
    const auto d = distance(p);
    if (d && *d > min_dist + per_metre * dist(p, sensor)) {
      ++n;
    }
  }
  return static_cast<double>(n) / static_cast<double>(points.size());
}

// --- AnomalyRegistry -------------------------------------------------------------------------

const char * to_string(AnomalyKind kind)
{
  return kind == AnomalyKind::kMoving ? "moving" : "unmapped";
}

Anomaly & AnomalyRegistry::add(AnomalyKind kind, const Point2D & p, double t)
{
  Anomaly a;
  a.id = next_id_++;
  a.kind = kind;
  a.position = p;
  a.first_seen = t;
  a.last_seen = t;
  a.sightings = 1;
  anomalies_.push_back(a);
  return anomalies_.back();
}

std::optional<int> AnomalyRegistry::observe(
  AnomalyKind kind, const Point2D & p, double /*distance*/, double t)
{
  // 1. Already known? Moving objects are followed only while they are being seen.
  Anomaly * best = nullptr;
  double best_d = std::numeric_limits<double>::infinity();
  for (auto & a : anomalies_) {
    if (a.kind != kind) {
      continue;
    }
    if (kind == AnomalyKind::kMoving && t - a.last_seen > p_.moving_track_timeout_sec) {
      continue;
    }
    const double d = dist(a.position, p);
    if (d <= p_.merge_radius && d < best_d) {
      best = &a;
      best_d = d;
    }
  }
  if (best != nullptr) {
    ++best->sightings;
    best->last_seen = t;
    if (kind == AnomalyKind::kMoving) {
      best->position = p;
    } else {
      // Running mean, capped so the estimate still settles if early sightings were off.
      const double w = 1.0 / std::min(best->sightings, 20);
      best->position.x += w * (p.x - best->position.x);
      best->position.y += w * (p.y - best->position.y);
    }
    return best->id;
  }

  if (p_.confirm_hits <= 1) {
    return add(kind, p, t).id;
  }

  // 2. A new anomaly must be seen in `confirm_hits` scans in a row (filters out single-scan
  //    glitches, brief localisation jumps and one-off speed spikes).
  candidates_.erase(
    std::remove_if(
      candidates_.begin(), candidates_.end(),
      [&](const Candidate & c) {return t - c.last_seen > p_.candidate_timeout_sec;}),
    candidates_.end());
  Candidate * cand = nullptr;
  best_d = std::numeric_limits<double>::infinity();
  for (auto & c : candidates_) {
    if (c.kind != kind) {
      continue;
    }
    const double d = dist(c.p, p);
    if (d <= p_.merge_radius && d < best_d) {
      cand = &c;
      best_d = d;
    }
  }
  if (cand == nullptr) {
    candidates_.push_back({kind, p, 1, t});
    return std::nullopt;
  }
  if (t > cand->last_seen) {  // count each scan once
    ++cand->hits;
    if (kind == AnomalyKind::kMoving) {
      cand->p = p;
    } else {
      cand->p.x += (p.x - cand->p.x) / cand->hits;
      cand->p.y += (p.y - cand->p.y) / cand->hits;
    }
    cand->last_seen = t;
  }
  if (cand->hits < p_.confirm_hits) {
    return std::nullopt;
  }
  Anomaly & a = add(kind, cand->p, t);
  a.sightings = cand->hits;
  candidates_.erase(candidates_.begin() + (cand - candidates_.data()));
  return a.id;
}

const Anomaly * AnomalyRegistry::find(int id) const
{
  for (const auto & a : anomalies_) {
    if (a.id == id) {
      return &a;
    }
  }
  return nullptr;
}

bool AnomalyRegistry::wants_photo(int id, double distance, double t) const
{
  const Anomaly * a = find(id);
  if (a == nullptr) {
    return false;
  }
  if (a->kind == AnomalyKind::kMoving) {
    return a->photos == 0 && t - last_moving_photo_ >= p_.moving_photo_cooldown_sec;
  }
  if (a->photos == 0) {
    return true;
  }
  if (distance < a->photo_distance * p_.rephoto_closer_ratio) {
    return true;
  }
  return p_.rephoto_after_sec > 0.0 && t - a->last_photo_time >= p_.rephoto_after_sec;
}

void AnomalyRegistry::photo_taken(int id, double distance, double t)
{
  for (auto & a : anomalies_) {
    if (a.id == id) {
      ++a.photos;
      a.last_photo_time = t;
      a.photo_distance = distance;
      if (a.kind == AnomalyKind::kMoving) {
        last_moving_photo_ = t;
      }
      return;
    }
  }
}

// --- camera projection & snapshots -----------------------------------------------------------

std::optional<cv::Point2d> project_point(
  const Intrinsics & k, double x_fwd, double y_left, double z_up)
{
  if (x_fwd < 0.05 || k.fx <= 0.0 || k.fy <= 0.0) {
    return std::nullopt;
  }
  return cv::Point2d(k.cx - k.fx * y_left / x_fwd, k.cy - k.fy * z_up / x_fwd);
}

std::string SnapshotRecord::to_json() const
{
  std::ostringstream o;
  o << std::fixed << std::setprecision(3);
  o << "{\"anomaly_id\": " << anomaly_id
    << ", \"kind\": \"" << to_string(kind) << "\""
    << ", \"photo\": " << photo_index
    << ", \"stamp\": " << stamp
    << ", \"wall_time\": \"" << json_escape(wall_time) << "\""
    << ", \"object_map\": [" << object_map.x << ", " << object_map.y << "]"
    << ", \"robot_map\": [" << robot_map.x << ", " << robot_map.y << ", " << robot_yaw << "]"
    << ", \"distance_m\": " << distance
    << ", \"bearing_deg\": " << std::setprecision(1) << bearing_deg;
  if (box) {
    o << ", \"box\": [" << box->x << ", " << box->y << ", " << box->width << ", "
      << box->height << "]";
  }
  o << ", \"file\": \"" << json_escape(file) << "\"}";
  return o.str();
}

cv::Mat annotate_snapshot(const cv::Mat & bgr, const SnapshotRecord & r)
{
  cv::Mat img = bgr.clone();
  const cv::Scalar colour = r.kind == AnomalyKind::kMoving ?
    cv::Scalar(40, 40, 235) : cv::Scalar(0, 150, 255);
  if (r.box) {
    cv::rectangle(img, *r.box, colour, 2);
    std::ostringstream tag;
    tag << '#' << r.anomaly_id << ' ' << to_string(r.kind);
    const int y = std::max(r.box->y - 6, 52);
    cv::putText(img, tag.str(), cv::Point(r.box->x, y), cv::FONT_HERSHEY_SIMPLEX, 0.55, colour, 2);
  }
  std::ostringstream hud;
  hud << "ANOMALY #" << r.anomaly_id << ' ' << to_string(r.kind) << " | " << std::fixed
      << std::setprecision(2) << r.distance << " m, " << std::setprecision(0) << r.bearing_deg
      << " deg | map (" << std::setprecision(1) << r.object_map.x << ", " << r.object_map.y
      << ")";
  cv::rectangle(img, cv::Point(0, 0), cv::Point(img.cols, 44), cv::Scalar(20, 20, 28), cv::FILLED);
  cv::putText(img, hud.str(), cv::Point(10, 19), cv::FONT_HERSHEY_SIMPLEX, 0.5, colour, 1);
  cv::putText(img, r.wall_time, cv::Point(10, 38), cv::FONT_HERSHEY_SIMPLEX, 0.45,
    cv::Scalar(210, 210, 210), 1);
  return img;
}

bool write_snapshot(const std::string & session_dir, const cv::Mat & annotated,
  const SnapshotRecord & r)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(session_dir, ec);
  if (ec || !cv::imwrite((fs::path(session_dir) / r.file).string(), annotated)) {
    return false;
  }
  std::ofstream log(fs::path(session_dir) / "anomalies.jsonl", std::ios::app);
  log << r.to_json() << '\n';
  return static_cast<bool>(log);
}

}  // namespace fsr
