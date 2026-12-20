#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/background_segm.hpp>

#include "factory_security_robot/anomaly.hpp"
#include "factory_security_robot/geometry.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
using fsr::Point2D;

struct ObstacleCluster
{
  double cx{0.0};
  double cy{0.0};
  double radius{0.15};
  double distance{0.0};
  double bearing_rad{0.0};
  double speed_mps{0.0};
  bool is_dynamic{false};
  bool camera_verified{false};
  bool is_unmapped{false};
  int anomaly_id{0};                ///< 0 = not (yet) an anomaly
  std::vector<Point2D> points;      ///< scan frame
};

struct CameraMotionBearing
{
  double bearing_rad{0.0};
  cv::Rect bbox;
};

std::string resolve_snapshot_dir(const std::string & configured_dir)
{
  namespace fs = std::filesystem;
  fs::path p(configured_dir);
  if (p.is_relative()) {
    const char * home = std::getenv("HOME");
    if (home != nullptr && std::string(home).size() > 0) {
      p = fs::path(home) / p;
    } else {
      p = fs::path("/tmp") / p;
    }
  }
  return p.string();
}

std::string local_time_string(const char * format)
{
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm_buf{};
  localtime_r(&t, &tm_buf);
  std::ostringstream oss;
  oss << std::put_time(&tm_buf, format);
  return oss.str();
}

Point2D transform_point(const geometry_msgs::msg::TransformStamped & tf, const Point2D & p)
{
  geometry_msgs::msg::PointStamped in, out;
  in.point.x = p.x;
  in.point.y = p.y;
  tf2::doTransform(in, out, tf);
  return {out.point.x, out.point.y};
}

fsr::Pose2D to_pose(const geometry_msgs::msg::TransformStamped & tf)
{
  return {tf.transform.translation.x, tf.transform.translation.y,
    tf2::getYaw(tf.transform.rotation)};
}
}  // namespace

class DynamicObstacleDetector : public rclcpp::Node
{
public:
  DynamicObstacleDetector() : Node("dynamic_obstacle_detector")
  {
    // LiDAR & clustering parameters
    min_range_ = this->declare_parameter<double>("min_range", 0.30);
    max_range_ = this->declare_parameter<double>("max_range", 12.0);
    cluster_tolerance_ = this->declare_parameter<double>("cluster_tolerance", 0.35);
    min_cluster_points_ = this->declare_parameter<int>("min_cluster_points", 5);
    max_cluster_diameter_ = this->declare_parameter<double>("max_cluster_diameter", 2.0);

    // Temporal velocity & camera fusion parameters
    max_assoc_distance_ = this->declare_parameter<double>("max_assoc_distance", 0.85);
    dynamic_speed_thresh_ = this->declare_parameter<double>("dynamic_speed_thresh", 0.22);
    alert_distance_ = this->declare_parameter<double>("alert_distance", 4.5);
    camera_hfov_rad_ = this->declare_parameter<double>("camera_hfov_rad", 1.3962634);
    fusion_angle_tol_rad_ = this->declare_parameter<double>("fusion_angle_tol_rad", 0.22);
    min_motion_area_px_ = this->declare_parameter<double>("min_motion_area_px", 450.0);

    // Ego-motion compensation: cluster speeds are measured in this fixed frame, and the
    // camera motion detector (MOG2) is trusted only while the robot itself is still.
    fixed_frame_ = this->declare_parameter<std::string>("fixed_frame", "odom");
    ego_still_speed_ = this->declare_parameter<double>("ego_still_speed", 0.05);
    ego_still_yaw_rate_ = this->declare_parameter<double>("ego_still_yaw_rate", 0.05);
    fsr::CentroidTracker::Params tp;
    tp.max_assoc_distance = max_assoc_distance_;
    tp.window_sec = this->declare_parameter<double>("speed_window_sec", 0.5);
    tracker_ = fsr::CentroidTracker(tp);

    // Anomaly capture: clusters that are not on the reference map (or that move) are
    // confirmed, remembered by map position and photographed once.
    enable_capture_ = this->declare_parameter<bool>("enable_anomaly_capture", true);
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    map_occupied_thresh_ = this->declare_parameter<int>("map_occupied_thresh", 50);
    unmapped_min_dist_ = this->declare_parameter<double>("unmapped_min_dist", 0.30);
    unmapped_dist_per_m_ = this->declare_parameter<double>("unmapped_dist_per_m", 0.04);
    unmapped_min_fraction_ = this->declare_parameter<double>("unmapped_min_fraction", 0.6);
    capture_max_distance_ = this->declare_parameter<double>("capture_max_distance", 4.5);
    max_image_age_sec_ = this->declare_parameter<double>("max_image_age_sec", 0.3);
    object_height_ = this->declare_parameter<double>("object_height", 1.0);
    // Scan-to-map pose correction before the map comparison (see fsr::ScanMatcher)
    fsr::ScanMatcher::Params mp;
    mp.max_shift = this->declare_parameter<double>("match_max_shift", mp.max_shift);
    mp.max_rot = this->declare_parameter<double>("match_max_rot", mp.max_rot);
    matcher_ = fsr::ScanMatcher(mp);
    match_min_inliers_ = this->declare_parameter<double>("match_min_inlier_fraction", 0.6);
    fsr::AnomalyRegistry::Params rp;
    rp.merge_radius = this->declare_parameter<double>("anomaly_merge_radius", rp.merge_radius);
    rp.confirm_hits = static_cast<int>(
      this->declare_parameter<int>("anomaly_confirm_scans", rp.confirm_hits));
    rp.rephoto_closer_ratio =
      this->declare_parameter<double>("rephoto_closer_ratio", rp.rephoto_closer_ratio);
    rp.rephoto_after_sec = this->declare_parameter<double>("rephoto_after_sec", rp.rephoto_after_sec);
    rp.moving_photo_cooldown_sec =
      this->declare_parameter<double>("moving_photo_cooldown_sec", rp.moving_photo_cooldown_sec);
    registry_ = fsr::AnomalyRegistry(rp);

    const auto scan_topic = this->declare_parameter<std::string>("scan_topic", "/scan");
    const auto image_topic =
      this->declare_parameter<std::string>("image_topic", "/front_camera/image_raw");
    const auto camera_info_topic =
      this->declare_parameter<std::string>("camera_info_topic", "/front_camera/camera_info");
    const auto map_topic = this->declare_parameter<std::string>("map_topic", "/map");
    const auto raw_snapshot_dir =
      this->declare_parameter<std::string>("snapshot_dir", "factory_security_snapshots");

    // One directory per run: <snapshot_dir>/<YYYYmmdd_HHMMSS>/{anomaly_*.jpg, anomalies.jsonl}
    session_dir_ = (std::filesystem::path(resolve_snapshot_dir(raw_snapshot_dir)) /
      local_time_string("%Y%m%d_%H%M%S")).string();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    mog2_ = cv::createBackgroundSubtractorMOG2(60, 25.0, false);

    auto sensor_qos = rclcpp::SensorDataQoS();
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, sensor_qos,
      std::bind(&DynamicObstacleDetector::scan_callback, this, std::placeholders::_1));

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, sensor_qos,
      std::bind(&DynamicObstacleDetector::image_callback, this, std::placeholders::_1));

    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr m) {
        std::lock_guard<std::mutex> lock(cam_mutex_);
        intrinsics_ = {m->k[0], m->k[4], m->k[2], m->k[5],
          static_cast<int>(m->width), static_cast<int>(m->height)};
      });

    auto map_qos = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, map_qos,
      std::bind(&DynamicObstacleDetector::map_callback, this, std::placeholders::_1));

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dynamic_obstacles/markers", 10);
    alert_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      "/dynamic_obstacles/alert", 10);
    debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/dynamic_obstacles/debug_image", 10);
    snapshot_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/security/snapshot_saved", 10);
    anomaly_pub_ = this->create_publisher<std_msgs::msg::String>("/security/anomaly", 10);
    anomaly_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/security/anomaly_markers", rclcpp::QoS(1).transient_local());

    RCLCPP_INFO(
      this->get_logger(),
      "DynamicObstacleDetector başlatıldı | LiDAR: %s | Kamera: %s | Anomali kaydı: %s (%s)",
      scan_topic.c_str(), image_topic.c_str(),
      enable_capture_ ? "AÇIK" : "KAPALI", session_dir_.c_str());
  }

private:
  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    auto field = std::make_shared<fsr::MapDistanceField>(
      msg->data, static_cast<int>(msg->info.width), static_cast<int>(msg->info.height),
      msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y,
      map_occupied_thresh_);
    std::lock_guard<std::mutex> lock(map_mutex_);
    map_field_ = field;
    RCLCPP_INFO(
      this->get_logger(), "Referans harita alındı: %ux%u, %.3f m/hücre.",
      msg->info.width, msg->info.height, msg->info.resolution);
  }

  /// Photograph anomaly `c` (already registered) with the latest camera frame.
  /// `object_map` is the corrected map position that is logged; `object_tf_map` the same
  /// object in the TF map frame, which places the box on the camera image.
  bool capture(
    const ObstacleCluster & c, const Point2D & object_map, const Point2D & object_tf_map,
    const fsr::Pose2D & correction, const rclcpp::Time & scan_stamp)
  {
    cv::Mat frame;
    rclcpp::Time frame_stamp;
    std::string frame_id;
    fsr::Intrinsics k;
    {
      std::lock_guard<std::mutex> lock(cam_mutex_);
      if (latest_frame_.empty()) {
        return false;
      }
      frame = latest_frame_;
      frame_stamp = latest_frame_stamp_;
      frame_id = latest_frame_id_;
      k = intrinsics_;
    }
    if (std::abs((frame_stamp - scan_stamp).seconds()) > max_image_age_sec_) {
      return false;  // camera lagging: try again with a later frame
    }

    fsr::SnapshotRecord r;
    r.anomaly_id = c.anomaly_id;
    const auto * known = registry_.find(c.anomaly_id);
    r.kind = known ? known->kind : fsr::AnomalyKind::kUnmapped;
    r.stamp = frame_stamp.seconds();
    r.wall_time = local_time_string("%Y-%m-%dT%H:%M:%S");
    r.object_map = object_map;
    r.distance = c.distance;
    r.bearing_deg = c.bearing_rad * 180.0 / M_PI;
    try {
      const auto robot = fsr::compose(
        correction, to_pose(tf_buffer_->lookupTransform(map_frame_, base_frame_, scan_stamp)));
      r.robot_map = {robot.x, robot.y};
      r.robot_yaw = robot.yaw;
    } catch (const tf2::TransformException &) {
    }
    r.box = object_box(object_tf_map, c.radius, frame_id, frame_stamp, k);
    r.photo_index = known ? known->photos + 1 : 1;
    std::ostringstream name;
    name << "anomaly_" << std::setw(3) << std::setfill('0') << r.anomaly_id << '_'
         << fsr::to_string(r.kind) << '_' << r.photo_index << ".jpg";
    r.file = name.str();

    if (!fsr::write_snapshot(session_dir_, fsr::annotate_snapshot(frame, r), r)) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000, "Fotoğraf yazılamadı: %s/%s",
        session_dir_.c_str(), r.file.c_str());
      return false;
    }
    registry_.photo_taken(c.anomaly_id, c.distance, scan_stamp.seconds());

    std_msgs::msg::String json;
    json.data = r.to_json();
    anomaly_pub_->publish(json);
    std_msgs::msg::String path;
    path.data = (std::filesystem::path(session_dir_) / r.file).string();
    snapshot_pub_->publish(path);
    RCLCPP_WARN(
      this->get_logger(), "Anomali #%d (%s) %.2f m, harita (%.2f, %.2f): %s",
      r.anomaly_id, fsr::to_string(r.kind), r.distance, object_map.x, object_map.y,
      path.data.c_str());
    return true;
  }

  /// Image rectangle of an object standing at `object_map` (radius r, `object_height_` tall).
  std::optional<cv::Rect> object_box(
    const Point2D & object_map, double radius, const std::string & camera_frame,
    const rclcpp::Time & stamp, const fsr::Intrinsics & k) const
  {
    if (k.fx <= 0.0 || camera_frame.empty()) {
      return std::nullopt;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(camera_frame, map_frame_, stamp,
          rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
    double u0 = 1e9, v0 = 1e9, u1 = -1e9, v1 = -1e9;
    bool any = false;
    for (const double z : {0.0, object_height_}) {
      geometry_msgs::msg::PointStamped in, out;
      in.point.x = object_map.x;
      in.point.y = object_map.y;
      in.point.z = z;
      tf2::doTransform(in, out, tf);
      for (const double dy : {-radius, radius}) {
        const auto px = fsr::project_point(k, out.point.x, out.point.y + dy, out.point.z);
        if (px) {
          u0 = std::min(u0, px->x);
          u1 = std::max(u1, px->x);
          v0 = std::min(v0, px->y);
          v1 = std::max(v1, px->y);
          any = true;
        }
      }
    }
    if (!any) {
      return std::nullopt;
    }
    const cv::Rect box(cv::Point(static_cast<int>(u0), static_cast<int>(v0)),
      cv::Point(static_cast<int>(u1), static_cast<int>(v1)));
    const cv::Rect clipped = box & cv::Rect(0, 0, k.width, k.height);
    return clipped.area() > 0 ? std::optional<cv::Rect>(clipped) : std::nullopt;
  }

  void publish_anomaly_markers()
  {
    visualization_msgs::msg::MarkerArray array;
    for (const auto & a : registry_.anomalies()) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = this->now();
      m.ns = "anomalies";
      m.id = a.id;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.pose.position.x = a.position.x;
      m.pose.position.y = a.position.y;
      m.pose.position.z = 0.5;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = 0.5;
      m.scale.z = 1.0;
      const bool moving = a.kind == fsr::AnomalyKind::kMoving;
      m.color.r = moving ? 0.92f : 1.0f;
      m.color.g = moving ? 0.16f : 0.55f;
      m.color.b = moving ? 0.16f : 0.0f;
      m.color.a = a.photos > 0 ? 0.85f : 0.35f;
      array.markers.push_back(m);

      visualization_msgs::msg::Marker t = m;
      t.ns = "anomaly_labels";
      t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      t.pose.position.z = 1.3;
      t.scale.z = 0.3;
      t.color.r = t.color.g = t.color.b = t.color.a = 1.0f;
      t.text = "#" + std::to_string(a.id) + " " + fsr::to_string(a.kind) + " (" +
        std::to_string(a.photos) + " foto)";
      array.markers.push_back(t);
    }
    anomaly_marker_pub_->publish(array);
  }

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "cv_bridge dönüşüm hatası: %s", e.what());
      return;
    }

    cv::Mat raw_frame = cv_ptr->image.clone();
    const rclcpp::Time frame_stamp(msg->header.stamp);

    cv::Mat fg_mask;
    mog2_->apply(cv_ptr->image, fg_mask);

    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(fg_mask, fg_mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(fg_mask, fg_mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(fg_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<CameraMotionBearing> detections;
    const double img_w = static_cast<double>(cv_ptr->image.cols);
    const double half_w = img_w * 0.5;

    for (const auto & contour : contours) {
      if (cv::contourArea(contour) < min_motion_area_px_) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      const double cx = static_cast<double>(box.x) + static_cast<double>(box.width) * 0.5;
      // ROS camera convention: +Y left (positive bearing left of image center)
      const double bearing = ((half_w - cx) / img_w) * camera_hfov_rad_;
      detections.push_back({bearing, box});

      cv::rectangle(cv_ptr->image, box, cv::Scalar(40, 220, 120), 2);
      cv::putText(
        cv_ptr->image, "MOTION",
        cv::Point(box.x, std::max(15, box.y - 6)),
        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(40, 220, 120), 1);
    }

    bool alert_active = false;
    {
      std::lock_guard<std::mutex> lock(cam_mutex_);
      latest_frame_ = std::move(raw_frame);
      latest_frame_stamp_ = frame_stamp;
      latest_frame_id_ = msg->header.frame_id;
      cam_motions_ = detections;
      last_cam_stamp_ = this->now();
      alert_active = last_alert_state_;
    }

    if (alert_active) {
      cv::putText(
        cv_ptr->image, "SECURITY ALERT: ANOMALY / DYNAMIC OBSTACLE",
        cv::Point(16, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 60, 255), 2);
    }

    debug_img_pub_->publish(*cv_ptr->toImageMsg());
  }

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 1. Convert valid LaserScan points to 2D Cartesian
    std::vector<Point2D> pts;
    pts.reserve(msg->ranges.size());
    for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r) || r < min_range_ || r > max_range_) {
        continue;
      }
      const double angle =
        static_cast<double>(msg->angle_min) +
        static_cast<double>(i) * static_cast<double>(msg->angle_increment);
      pts.push_back({r * std::cos(angle), r * std::sin(angle)});
    }

    // 2. Jump-distance clustering (seam-aware for 360° scans); long walls are rejected
    fsr::ClusterParams cp;
    cp.tolerance = cluster_tolerance_;
    cp.min_points = static_cast<std::size_t>(std::max(1, min_cluster_points_));
    cp.max_diameter = max_cluster_diameter_;
    const double span =
      static_cast<double>(msg->angle_increment) * static_cast<double>(msg->ranges.size());
    const bool full_circle = span >= 2.0 * M_PI - 2.0 * std::abs(msg->angle_increment);

    std::vector<ObstacleCluster> current_clusters;
    for (const auto & raw : fsr::cluster_scan(pts, cp, full_circle)) {
      ObstacleCluster c;
      c.cx = raw.centroid.x;
      c.cy = raw.centroid.y;
      c.radius = std::max(0.15, raw.radius);
      c.distance = std::hypot(c.cx, c.cy);
      c.bearing_rad = std::atan2(c.cy, c.cx);
      c.points = raw.points;
      current_clusters.push_back(c);
    }

    // 3. Ego-motion: sensor pose in the fixed frame at the scan time
    const rclcpp::Time now_stamp(msg->header.stamp);
    std::optional<geometry_msgs::msg::TransformStamped> sensor_in_fixed;
    try {
      sensor_in_fixed = tf_buffer_->lookupTransform(
        fixed_frame_, msg->header.frame_id, now_stamp, rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "%s -> %s TF yok, hız tahmini atlanıyor: %s",
        msg->header.frame_id.c_str(), fixed_frame_.c_str(), e.what());
    }

    std::vector<Point2D> fixed_centroids;
    bool ego_still = false;
    const double dt = has_prev_scan_ ? (now_stamp - prev_scan_stamp_).seconds() : 0.0;
    if (sensor_in_fixed) {
      for (const auto & c : current_clusters) {
        geometry_msgs::msg::PointStamped in, out;
        in.point.x = c.cx;
        in.point.y = c.cy;
        tf2::doTransform(in, out, *sensor_in_fixed);
        fixed_centroids.push_back({out.point.x, out.point.y});
      }
      const auto & t = sensor_in_fixed->transform;
      const double yaw = tf2::getYaw(t.rotation);
      if (has_prev_sensor_pose_ && dt > 0.01) {
        const double ego_v =
          std::hypot(t.translation.x - prev_sensor_x_, t.translation.y - prev_sensor_y_) / dt;
        const double ego_w = std::abs(std::remainder(yaw - prev_sensor_yaw_, 2.0 * M_PI)) / dt;
        ego_still = ego_v < ego_still_speed_ && ego_w < ego_still_yaw_rate_;
      }
      prev_sensor_x_ = t.translation.x;
      prev_sensor_y_ = t.translation.y;
      prev_sensor_yaw_ = yaw;
      has_prev_sensor_pose_ = true;
    } else {
      has_prev_sensor_pose_ = false;
    }

    // 4. Speeds from fixed-frame tracks over a time window (none without TF)
    std::vector<double> speeds;
    if (sensor_in_fixed) {
      speeds = tracker_.update(fixed_centroids, now_stamp.seconds());
    } else {
      tracker_.reset();
    }

    std::vector<CameraMotionBearing> cam_snapshot;
    bool cam_fresh = false;
    {
      std::lock_guard<std::mutex> lock(cam_mutex_);
      cam_snapshot = cam_motions_;
      cam_fresh = !cam_snapshot.empty() && ((this->now() - last_cam_stamp_).seconds() < 0.5);
    }

    // Scan frame -> map at the scan time, for the map comparison and anomaly positions
    std::shared_ptr<const fsr::MapDistanceField> field;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      field = map_field_;
    }
    std::optional<geometry_msgs::msg::TransformStamped> sensor_in_map;
    if (enable_capture_ && field && field->valid()) {
      try {
        sensor_in_map = tf_buffer_->lookupTransform(
          map_frame_, msg->header.frame_id, now_stamp, rclcpp::Duration::from_seconds(0.05));
      } catch (const tf2::TransformException &) {
      }
    }

    // Fit the whole scan to the map around the TF pose. If even the best fit leaves too
    // few points on the map, the robot is not where localisation says: judge nothing.
    std::optional<fsr::Pose2D> sensor_pose;   // corrected sensor pose in the map
    fsr::Pose2D correction;                    // corrected map <- TF map
    if (sensor_in_map) {
      const fsr::Pose2D tf_pose = to_pose(*sensor_in_map);
      const auto fit = matcher_.match(*field, pts, tf_pose);
      if (fit.inlier_fraction >= match_min_inliers_) {
        sensor_pose = fit.pose;
        correction = fsr::compose(fit.pose, fsr::inverse(tf_pose));
      } else {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "Tarama haritaya oturmuyor (%%%.0f nokta, eşik %%%.0f): konum güvenilmez, "
          "anomali değerlendirmesi atlanıyor.",
          100.0 * fit.inlier_fraction, 100.0 * match_min_inliers_);
      }
    }

    bool security_alert = false;
    std::size_t dynamic_count = 0;
    std::size_t unmapped_count = 0;
    ObstacleCluster * to_photograph = nullptr;
    Point2D to_photograph_map;
    Point2D to_photograph_tf_map;

    for (std::size_t k = 0; k < current_clusters.size(); ++k) {
      auto & c = current_clusters[k];
      if (k < speeds.size()) {
        c.speed_mps = speeds[k];
        c.is_dynamic = c.speed_mps >= dynamic_speed_thresh_;
      }

      const bool in_front_fov = std::abs(c.bearing_rad) <= camera_hfov_rad_ * 0.5;

      // 5. LiDAR-Camera angular sector fusion. Background subtraction sees the whole scene
      //    "move" while the robot drives, so camera motion only counts when the robot is still.
      if (cam_fresh && ego_still && in_front_fov) {
        for (const auto & cam_det : cam_snapshot) {
          if (std::abs(c.bearing_rad - cam_det.bearing_rad) <= fusion_angle_tol_rad_) {
            c.camera_verified = true;
            c.is_dynamic = true;
            break;
          }
        }
      }

      // 6. Map comparison: most of the cluster's points must lie away from anything on the
      //    reference map (tolerates the localisation error of AMCL).
      if (sensor_pose && c.distance <= capture_max_distance_) {
        std::vector<Point2D> in_map;
        in_map.reserve(c.points.size());
        for (const auto & p : c.points) {
          in_map.push_back(fsr::apply(*sensor_pose, p));
        }
        const Point2D sensor{sensor_pose->x, sensor_pose->y};
        c.is_unmapped = field->unmapped_fraction(
          in_map, sensor, unmapped_min_dist_, unmapped_dist_per_m_) >= unmapped_min_fraction_;

        // 7. Anomaly registry: confirm over several scans, then photograph once. Only objects
        //    that are not on the map count; "moving" additionally needs a LiDAR speed (the
        //    camera motion detector alone is not enough: MOG2 sees everything move while it
        //    learns the background, and the visible face of a shelf shifts its centroid).
        if (c.is_unmapped) {
          ++unmapped_count;
          const Point2D centre = fsr::apply(*sensor_pose, {c.cx, c.cy});
          const bool lidar_moving = c.speed_mps >= dynamic_speed_thresh_;
          const auto kind = lidar_moving ? fsr::AnomalyKind::kMoving : fsr::AnomalyKind::kUnmapped;
          if (const auto id = registry_.observe(kind, centre, c.distance, now_stamp.seconds())) {
            c.anomaly_id = *id;
            if (in_front_fov && registry_.wants_photo(*id, c.distance, now_stamp.seconds()) &&
              (to_photograph == nullptr || c.distance < to_photograph->distance))
            {
              to_photograph = &c;
              to_photograph_map = centre;
              to_photograph_tf_map = transform_point(*sensor_in_map, {c.cx, c.cy});
            }
          }
        }
      }

      if (c.is_dynamic) {
        ++dynamic_count;
      }
      if ((c.is_dynamic || c.is_unmapped) && c.distance <= alert_distance_) {
        security_alert = true;
      }
    }

    // At most one photo per scan: the closest anomaly in view that still wants one
    if (to_photograph != nullptr) {
      capture(*to_photograph, to_photograph_map, to_photograph_tf_map, correction, now_stamp);
    }
    if (sensor_in_map &&
      (this->now() - last_marker_pub_).seconds() >= 1.0)
    {
      publish_anomaly_markers();
      last_marker_pub_ = this->now();
    }

    prev_scan_stamp_ = now_stamp;
    has_prev_scan_ = true;

    {
      std::lock_guard<std::mutex> lock(cam_mutex_);
      last_alert_state_ = security_alert;
    }

    std_msgs::msg::Bool alert_msg;
    alert_msg.data = security_alert;
    alert_pub_->publish(alert_msg);

    publish_markers(current_clusters, msg->header);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Kümeler: %zu | Dinamik: %zu | Haritada olmayan: %zu | Kayıtlı anomali: %zu | Uyarı: %s",
      current_clusters.size(), dynamic_count, unmapped_count, registry_.anomalies().size(),
      security_alert ? "AKTİF" : "YOK");
  }

  void publish_markers(
    const std::vector<ObstacleCluster> & clusters,
    const std_msgs::msg::Header & header)
  {
    visualization_msgs::msg::MarkerArray array;

    visualization_msgs::msg::Marker clear_all;
    clear_all.header = header;
    clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear_all);

    int id = 0;
    for (const auto & c : clusters) {
      visualization_msgs::msg::Marker m;
      m.header = header;
      m.ns = "obstacles";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = c.cx;
      m.pose.position.y = c.cy;
      m.pose.position.z = 0.45;
      m.pose.orientation.w = 1.0;
      m.scale.x = c.radius * 2.0;
      m.scale.y = c.radius * 2.0;
      m.scale.z = 0.9;
      m.color.a = 0.80f;

      if (c.is_unmapped) {
        // Magenta/Violet: Unmapped object (not on initial /map -> photo saved)
        m.color.r = 0.78f;
        m.color.g = 0.25f;
        m.color.b = 0.96f;
      } else if (c.camera_verified) {
        // Red: LiDAR + Camera fused dynamic obstacle
        m.color.r = 0.95f;
        m.color.g = 0.18f;
        m.color.b = 0.22f;
      } else if (c.is_dynamic) {
        // Amber: LiDAR-only moving obstacle
        m.color.r = 0.96f;
        m.color.g = 0.62f;
        m.color.b = 0.12f;
      } else {
        // Muted slate-blue: static mapped cluster
        m.color.r = 0.38f;
        m.color.g = 0.55f;
        m.color.b = 0.85f;
        m.color.a = 0.35f;
      }
      array.markers.push_back(m);
    }

    marker_pub_->publish(array);
  }

  double min_range_;
  double max_range_;
  double cluster_tolerance_;
  int min_cluster_points_;
  double max_cluster_diameter_;
  double max_assoc_distance_;
  double dynamic_speed_thresh_;
  double alert_distance_;
  double camera_hfov_rad_;
  double fusion_angle_tol_rad_;
  double min_motion_area_px_;

  bool enable_capture_;
  std::string map_frame_;
  std::string base_frame_;
  int map_occupied_thresh_;
  double unmapped_min_dist_;
  double unmapped_dist_per_m_;
  double unmapped_min_fraction_;
  double capture_max_distance_;
  double max_image_age_sec_;
  double object_height_;
  std::string session_dir_;
  fsr::AnomalyRegistry registry_;
  fsr::ScanMatcher matcher_;
  double match_min_inliers_;
  rclcpp::Time last_marker_pub_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex map_mutex_;
  std::shared_ptr<const fsr::MapDistanceField> map_field_;

  cv::Ptr<cv::BackgroundSubtractorMOG2> mog2_;
  std::mutex cam_mutex_;
  cv::Mat latest_frame_;
  rclcpp::Time latest_frame_stamp_{0, 0, RCL_ROS_TIME};
  std::string latest_frame_id_;
  fsr::Intrinsics intrinsics_;
  std::vector<CameraMotionBearing> cam_motions_;
  rclcpp::Time last_cam_stamp_{0, 0, RCL_ROS_TIME};
  bool last_alert_state_{false};


  fsr::CentroidTracker tracker_;
  std::string fixed_frame_;
  double ego_still_speed_;
  double ego_still_yaw_rate_;
  bool has_prev_sensor_pose_{false};
  double prev_sensor_x_{0.0};
  double prev_sensor_y_{0.0};
  double prev_sensor_yaw_{0.0};
  rclcpp::Time prev_scan_stamp_{0, 0, RCL_ROS_TIME};
  bool has_prev_scan_{false};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr alert_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr snapshot_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr anomaly_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr anomaly_marker_pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
