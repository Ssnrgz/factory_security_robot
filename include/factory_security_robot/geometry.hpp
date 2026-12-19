// Copyright 2026 Şevval Eymen Nergiz.
//
// ROS-independent geometry used by the detector and the auto mapper (unit-tested).
#pragma once

#include <cstddef>
#include <deque>
#include <vector>

namespace fsr
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct Cluster
{
  Point2D centroid;         ///< in the frame of the input points
  double radius{0.0};       ///< max distance of a member point from the centroid
  std::size_t size{0};
  std::vector<Point2D> points;  ///< member points, in scan order
};

struct ClusterParams
{
  double tolerance = 0.35;        ///< max gap between neighbouring scan points [m]
  std::size_t min_points = 5;
  double max_diameter = 2.0;      ///< larger clusters are walls/shelves, not obstacles [m]
};

/**
 * Jump-distance clustering of scan points given in scan order.
 * If `full_circle` is true (360° LiDAR), the last and first groups are merged when the
 * gap between them is within tolerance, so an object at the scan seam is not split in two.
 */
std::vector<Cluster> cluster_scan(
  const std::vector<Point2D> & points, const ClusterParams & p, bool full_circle);

/**
 * Speed of each current cluster, by one-to-one nearest-neighbour association with the
 * previous clusters within `max_assoc_distance`. Both sets must be in the same FIXED frame
 * (e.g. odom); otherwise the robot's own motion shows up as obstacle speed.
 * Unmatched clusters get speed 0. Returns an empty vector if dt <= 0.
 */
std::vector<double> estimate_speeds(
  const std::vector<Point2D> & current, const std::vector<Point2D> & previous,
  double dt, double max_assoc_distance);

/// Pairs (current index, previous index) from one-to-one nearest-neighbour association.
std::vector<std::pair<std::size_t, std::size_t>> associate(
  const std::vector<Point2D> & current, const std::vector<Point2D> & previous,
  double max_assoc_distance);

/**
 * Tracks cluster centroids in a FIXED frame and reports their speed over a time window.
 *
 * Frame-to-frame centroid differences are dominated by LiDAR angular quantisation (a 1°
 * scan moves the centroid of a 25 cm pillar by 2-3 cm between frames, i.e. ~0.25 m/s at
 * 10 Hz), so speed is measured as displacement over `window_sec` instead.
 */
class CentroidTracker
{
public:
  struct Params
  {
    double max_assoc_distance = 0.85;  ///< [m] between consecutive observations
    double window_sec = 0.5;           ///< speed baseline
    double min_span_sec = 0.3;         ///< below this, speed is reported as 0 (unknown)
    double drop_after_sec = 1.0;       ///< forget tracks not seen for this long
  };

  CentroidTracker() = default;
  explicit CentroidTracker(const Params & p) : p_(p) {}

  /// Feed one scan's centroids (fixed frame) at time t; returns one speed per centroid.
  std::vector<double> update(const std::vector<Point2D> & centroids, double t);

  void reset() {tracks_.clear();}
  std::size_t track_count() const {return tracks_.size();}

private:
  struct Sample {double t; Point2D p;};
  struct Track {std::deque<Sample> history;};

  Params p_;
  std::vector<Track> tracks_;
};

/**
 * Travel distance along a circular arc of curvature `kappa` (1/m), forward (dir = +1) or
 * backward (dir = -1), before any obstacle point comes within `safety_radius` of the robot
 * centre. Points are in the robot frame. Returns `max_dist` if the arc is clear.
 * `min_clearance` receives the smallest obstacle distance seen along the evaluated part.
 */
double arc_clearance(
  const std::vector<Point2D> & points, double kappa, double dir, double max_dist,
  double safety_radius, double step, double & min_clearance);

}  // namespace fsr
