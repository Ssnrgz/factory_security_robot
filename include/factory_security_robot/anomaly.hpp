// Copyright 2026 Şevval Eymen Nergiz.
//
// Patrol anomaly logic, independent of ROS (unit-tested):
//  * MapDistanceField - is a LiDAR cluster part of the reference map or new?
//  * AnomalyRegistry  - confirms candidates over several scans and remembers every anomaly
//                       by map position, so one object is photographed once, not every scan.
//  * project_point / snapshot annotation + session log on disk.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "factory_security_robot/geometry.hpp"

namespace fsr
{

/// Distance from any map position to the nearest occupied cell of an occupancy grid.
class MapDistanceField
{
public:
  MapDistanceField() = default;
  /// `data` is row-major nav_msgs/OccupancyGrid data (-1 unknown, 0..100), row 0 at origin.
  MapDistanceField(
    const std::vector<int8_t> & data, int width, int height, double resolution,
    double origin_x, double origin_y, int occupied_thresh);

  bool valid() const {return !dist_.empty();}

  /// Metres to the nearest occupied cell; nullopt outside the map or in unknown space.
  std::optional<double> distance(const Point2D & p) const;

  /**
   * Fraction of `points` (map frame) that lie more than `min_dist` from anything on the
   * map. Points outside the map or in unknown space count as "on the map": the robot can
   * only claim something is new where the map says the space was free.
   */
  double unmapped_fraction(const std::vector<Point2D> & points, double min_dist) const;

  /// Same, with a tolerance that grows with the range r of each point from `sensor`:
  /// min_dist + per_metre * r (a heading error of e rad shifts a point by ~e * r).
  double unmapped_fraction(
    const std::vector<Point2D> & points, const Point2D & sensor, double min_dist,
    double per_metre) const;

private:
  cv::Mat dist_;     // CV_32F, metres
  cv::Mat unknown_;  // CV_8U, 1 = unknown cell
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
};

enum class AnomalyKind {kUnmapped, kMoving};
const char * to_string(AnomalyKind kind);

struct Anomaly
{
  int id{0};
  AnomalyKind kind{AnomalyKind::kUnmapped};
  Point2D position;          ///< map frame (running mean of the sightings)
  double first_seen{0.0};
  double last_seen{0.0};
  int sightings{0};
  int photos{0};
  double last_photo_time{0.0};
  double photo_distance{0.0};  ///< robot distance when the last photo was taken
};

class AnomalyRegistry
{
public:
  struct Params
  {
    double merge_radius = 0.8;          ///< same anomaly if within this distance [m]
    int confirm_hits = 3;               ///< scans needed before a candidate becomes an anomaly
    double candidate_timeout_sec = 1.5; ///< a candidate not seen for this long is dropped
    double rephoto_closer_ratio = 0.6;  ///< photo again when this much closer than last time
    double rephoto_after_sec = 0.0;     ///< photo again after this long (0 = never)
    double moving_track_timeout_sec = 1.0;
    double moving_photo_cooldown_sec = 5.0;  ///< between photos of moving objects
  };

  AnomalyRegistry() = default;
  explicit AnomalyRegistry(const Params & p) : p_(p) {}

  /**
   * Report one sighting (map frame) at time `t`, `distance` metres from the robot.
   * Returns the id of the anomaly it belongs to, or nullopt while it is still an
   * unconfirmed candidate.
   */
  std::optional<int> observe(AnomalyKind kind, const Point2D & p, double distance, double t);

  /// Should the anomaly be photographed now (first photo, much closer, or due again)?
  bool wants_photo(int id, double distance, double t) const;
  void photo_taken(int id, double distance, double t);

  const Anomaly * find(int id) const;
  const std::vector<Anomaly> & anomalies() const {return anomalies_;}

private:
  struct Candidate {AnomalyKind kind; Point2D p; int hits; double last_seen;};

  Anomaly & add(AnomalyKind kind, const Point2D & p, double t);

  Params p_;
  std::vector<Anomaly> anomalies_;
  std::vector<Candidate> candidates_;
  int next_id_{1};
  double last_moving_photo_{-1e9};
};

/// Pinhole intrinsics (from sensor_msgs/CameraInfo K).
struct Intrinsics
{
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  int width{0}, height{0};
};

/**
 * Pixel of a point given in the camera's body frame (x forward, y left, z up), as the
 * Gazebo camera plugin publishes it. nullopt behind the camera.
 */
std::optional<cv::Point2d> project_point(
  const Intrinsics & k, double x_fwd, double y_left, double z_up);

/// One saved anomaly photo; also the JSON line written to the session log.
struct SnapshotRecord
{
  int anomaly_id{0};
  AnomalyKind kind{AnomalyKind::kUnmapped};
  int photo_index{1};
  double stamp{0.0};           ///< ROS time of the image [s]
  std::string wall_time;       ///< ISO-8601 local time
  Point2D object_map;
  Point2D robot_map;
  double robot_yaw{0.0};
  double distance{0.0};
  double bearing_deg{0.0};
  std::optional<cv::Rect> box;  ///< object in the image, if it projects into it
  std::string file;             ///< file name inside the session directory

  std::string to_json() const;
};

/// Draws the box and a telemetry banner on a copy of `bgr`.
cv::Mat annotate_snapshot(const cv::Mat & bgr, const SnapshotRecord & r);

/// Writes `<session>/<file>` and appends the record to `<session>/anomalies.jsonl`.
bool write_snapshot(const std::string & session_dir, const cv::Mat & annotated,
  const SnapshotRecord & r);

}  // namespace fsr
