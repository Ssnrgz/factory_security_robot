#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "factory_security_robot/geometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using fsr::Point2D;

double normalize_angle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

enum class DriveMode
{
  FORWARD,
  BRAKE_BEFORE_REVERSE,
  REVERSE_ESCAPE
};
}  // namespace

class AutoMapperNode : public rclcpp::Node
{
public:
  AutoMapperNode() : Node("auto_mapper_node")
  {
    // Conservative, precision Ackermann speeds for clean SLAM mapping
    cruise_speed_ = this->declare_parameter<double>("cruise_speed", 0.36);
    min_speed_ = this->declare_parameter<double>("min_speed", 0.14);
    reverse_speed_ = this->declare_parameter<double>("reverse_speed", -0.26);
    max_angular_z_ = this->declare_parameter<double>("max_angular_z", 0.55);

    // Safety bubble around the rover (0.46 m wide over the wheels, 0.48 m long)
    robot_safety_radius_ = this->declare_parameter<double>("robot_safety_radius", 0.44);
    min_safe_arc_dist_ = this->declare_parameter<double>("min_safe_arc_dist", 1.25);
    max_arc_eval_dist_ = this->declare_parameter<double>("max_arc_eval_dist", 3.50);
    emergency_front_dist_ = this->declare_parameter<double>("emergency_front_dist", 0.68);
    rear_stop_dist_ = this->declare_parameter<double>("rear_stop_dist", 0.60);

    // Recovery & stuck detection
    brake_duration_sec_ = this->declare_parameter<double>("brake_duration_sec", 0.35);
    reverse_duration_sec_ = this->declare_parameter<double>("reverse_duration_sec", 2.4);
    stuck_timeout_sec_ = this->declare_parameter<double>("stuck_timeout_sec", 3.5);
    stuck_min_move_m_ = this->declare_parameter<double>("stuck_min_move_m", 0.10);
    scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 0.5);

    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    const auto scan_topic = this->declare_parameter<std::string>("scan_topic", "/scan");
    const auto map_topic = this->declare_parameter<std::string>("map_topic", "/map");
    const auto odom_topic = this->declare_parameter<std::string>("odom_topic", "/odom");
    const auto cmd_topic = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&AutoMapperNode::scan_callback, this, std::placeholders::_1));

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&AutoMapperNode::map_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      std::bind(&AutoMapperNode::odom_callback, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);

    last_progress_time_ = this->now();

    // Safety watchdog on the node clock: if the LiDAR stops, stop the robot instead of
    // letting the drive plugin keep executing the last command.
    watchdog_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(0.1), [this]() {
        if (has_scan_ && (this->now() - last_scan_time_).seconds() > scan_timeout_sec_) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000, "LiDAR verisi kesildi -> robot durduruldu.");
          cmd_pub_->publish(geometry_msgs::msg::Twist());
          mode_ = DriveMode::FORWARD;
          smoothed_angular_z_ = 0.0;
        }
      });

    RCLCPP_INFO(
      this->get_logger(),
      "AutoMapperNode (Hassas Ackermann Yay Simülasyonu + Frontier) başlatıldı | güvenlik yarıçapı: %.2fm",
      robot_safety_radius_);
  }

private:
  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    latest_map_ = msg;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const double x = msg->pose.pose.position.x;
    const double y = msg->pose.pose.position.y;
    const auto now = this->now();

    if (!has_odom_) {
      last_progress_x_ = x;
      last_progress_y_ = y;
      last_progress_time_ = now;
      has_odom_ = true;
      return;
    }

    if (std::hypot(x - last_progress_x_, y - last_progress_y_) >= stuck_min_move_m_) {
      last_progress_x_ = x;
      last_progress_y_ = y;
      last_progress_time_ = now;
      consecutive_stucks_ = 0;
    }
  }

  // Forward/backward Ackermann arc rollout against the current scan (see fsr::arc_clearance).
  double evaluate_arc_clearance(
    const std::vector<Point2D> & scan_pts, double kappa, double dir, double max_dist,
    double & out_min_lateral_clearance) const
  {
    return fsr::arc_clearance(
      scan_pts, kappa, dir, max_dist, robot_safety_radius_, 0.14, out_min_lateral_clearance);
  }

  bool compute_frontier_bearing(double & out_bearing_rad, std::size_t & out_frontier_count)
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map = latest_map_;
    }
    if (!map || map->info.width < 10 || map->info.height < 10 || map->info.resolution <= 0.0f) {
      return false;
    }

    double rx = 0.0;
    double ry = 0.0;
    double ryaw = 0.0;
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      ryaw = tf2::getYaw(tf.transform.rotation);
    } catch (const tf2::TransformException &) {
      return false;
    }

    const int w = static_cast<int>(map->info.width);
    const int h = static_cast<int>(map->info.height);
    const double res = map->info.resolution;
    const double ox = map->info.origin.position.x;
    const double oy = map->info.origin.position.y;

    double best_score = -1e9;
    double best_bearing = 0.0;
    std::size_t frontier_cells = 0;

    for (int gy = 3; gy < h - 3; gy += 3) {
      for (int gx = 3; gx < w - 3; gx += 3) {
        if (map->data[static_cast<std::size_t>(gy * w + gx)] != 0) {
          continue;
        }
        bool has_unknown = false;
        bool near_wall = false;
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            const int8_t v = map->data[static_cast<std::size_t>((gy + dy) * w + (gx + dx))];
            if (v == -1 && std::abs(dx) <= 1 && std::abs(dy) <= 1) {
              has_unknown = true;
            }
            if (v >= 50) {
              near_wall = true;
            }
          }
        }
        if (!has_unknown || near_wall) {
          continue;
        }

        ++frontier_cells;
        const double wx = ox + (gx + 0.5) * res;
        const double wy = oy + (gy + 0.5) * res;
        const double dist = std::hypot(wx - rx, wy - ry);
        if (dist < 1.5 || dist > 14.0) {
          continue;
        }

        const double bearing = normalize_angle(std::atan2(wy - ry, wx - rx) - ryaw);
        const double score = -0.50 * dist - 1.20 * std::abs(bearing);
        if (score > best_score) {
          best_score = score;
          best_bearing = bearing;
        }
      }
    }

    out_frontier_count = frontier_cells;
    if (best_score > -1e8) {
      out_bearing_rad = best_bearing;
      return true;
    }
    return false;
  }

public:
  void stop_robot()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    last_scan_time_ = this->now();
    has_scan_ = true;
    // 1. Subsample valid LiDAR points into Cartesian (robot frame)
    std::vector<Point2D> pts;
    pts.reserve(msg->ranges.size() / 2 + 1);

    double front_cone_min = 10.0;
    double rear_cone_min = 10.0;
    double left_clear_sum = 0.0;
    double right_clear_sum = 0.0;
    int left_cnt = 0;
    int right_cnt = 0;

    for (std::size_t i = 0; i < msg->ranges.size(); i += 2) {
      const float r = msg->ranges[i];
      if (!std::isfinite(r) || r < 0.22f || r > 10.0f) {
        continue;
      }
      const double d = static_cast<double>(r);
      const double angle = normalize_angle(
        static_cast<double>(msg->angle_min) +
        static_cast<double>(i) * static_cast<double>(msg->angle_increment));
      const double deg = angle * 180.0 / M_PI;

      // Only keep points within 4.5m for fast arc rollout
      if (d <= 4.5) {
        pts.push_back({d * std::cos(angle), d * std::sin(angle)});
      }

      if (deg >= -55.0 && deg <= 55.0) {
        front_cone_min = std::min(front_cone_min, d);
      }
      if (std::abs(deg) >= 130.0) {
        rear_cone_min = std::min(rear_cone_min, d);
      }
      if (deg > 25.0 && deg <= 110.0) {
        left_clear_sum += std::min(d, 5.0);
        ++left_cnt;
      } else if (deg < -25.0 && deg >= -110.0) {
        right_clear_sum += std::min(d, 5.0);
        ++right_cnt;
      }
    }

    const double left_avg = left_cnt > 0 ? (left_clear_sum / left_cnt) : 2.0;
    const double right_avg = right_cnt > 0 ? (right_clear_sum / right_cnt) : 2.0;
    const auto now = this->now();

    // Update frontier heading every 0.6s
    if ((now - last_frontier_query_).seconds() >= 0.6) {
      last_frontier_query_ = now;
      has_frontier_ = compute_frontier_bearing(frontier_bearing_, frontier_count_);
    }

    geometry_msgs::msg::Twist cmd;

    // 2. Handle BRAKE_BEFORE_REVERSE state (kills forward inertia before reversing)
    if (mode_ == DriveMode::BRAKE_BEFORE_REVERSE) {
      if ((now - mode_start_).seconds() >= brake_duration_sec_) {
        mode_ = DriveMode::REVERSE_ESCAPE;
        mode_start_ = now;
      }
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      cmd_pub_->publish(cmd);
      return;
    }

    // 3. Handle REVERSE_ESCAPE state (evaluates reverse arcs to avoid backing into walls)
    if (mode_ == DriveMode::REVERSE_ESCAPE) {
      const double elapsed = (now - mode_start_).seconds();
      if (elapsed >= reverse_duration_sec_ || rear_cone_min < rear_stop_dist_) {
        mode_ = DriveMode::FORWARD;
        smoothed_angular_z_ = 0.0;
        last_progress_time_ = now;
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_pub_->publish(cmd);
        return;
      }

      // Evaluate left-reverse vs right-reverse arc clearance
      double lat_l = 0.0;
      double lat_r = 0.0;
      const double clear_pos = evaluate_arc_clearance(pts, +0.75, -1.0, 2.0, lat_l);
      const double clear_neg = evaluate_arc_clearance(pts, -0.75, -1.0, 2.0, lat_r);

      double rev_kappa = reverse_kappa_;
      if (rev_kappa > 0.0 && clear_pos < 0.55 && clear_neg > clear_pos) {
        rev_kappa = -0.75;
      } else if (rev_kappa < 0.0 && clear_neg < 0.55 && clear_pos > clear_neg) {
        rev_kappa = +0.75;
      }

      cmd.linear.x = reverse_speed_;
      // In ROS Twist, angular.z = linear.x * kappa
      cmd.angular.z = std::clamp(cmd.linear.x * rev_kappa, -max_angular_z_, max_angular_z_);
      cmd_pub_->publish(cmd);
      return;
    }

    // 4. FORWARD mode: Evaluate 15 candidate Ackermann arcs (curvature -0.95 .. +0.95 1/m)
    constexpr int kNumArcs = 15;
    constexpr double kMaxKappa = 0.95;

    double best_score = -1e9;
    double best_kappa = 0.0;
    double best_clearance = 0.0;
    bool found_safe_arc = false;

    const double desired_bearing = has_frontier_ ? frontier_bearing_ : 0.0;

    for (int i = 0; i < kNumArcs; ++i) {
      const double frac = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(kNumArcs - 1);
      const double kappa = frac * kMaxKappa;

      double min_lat = 0.0;
      const double clearance =
        evaluate_arc_clearance(pts, kappa, +1.0, max_arc_eval_dist_, min_lat);

      if (clearance < min_safe_arc_dist_) {
        continue;  // Reject any arc that gets close to an obstacle within min_safe_arc_dist_
      }

      found_safe_arc = true;
      // Heading after traveling 1.5m along this arc
      const double arc_heading = kappa * 1.5;
      const double frontier_align = std::cos(arc_heading - desired_bearing);
      const double straight_bonus = 1.0 - 0.35 * std::abs(frac);

      // Safety & clearance dominate; frontier only gently guides between safe corridors
      const double score =
        2.4 * clearance +
        1.8 * std::min(min_lat, 1.5) +
        (has_frontier_ ? 0.9 * frontier_align : 0.0) +
        0.4 * straight_bonus;

      if (score > best_score) {
        best_score = score;
        best_kappa = kappa;
        best_clearance = clearance;
      }
    }

    const double since_progress = (now - last_progress_time_).seconds();
    const bool is_stuck = has_odom_ && (since_progress > stuck_timeout_sec_);

    // 5. If no safe forward arc exists OR front emergency bubble breached OR stuck -> brake & reverse
    if (!found_safe_arc || front_cone_min < emergency_front_dist_ || is_stuck) {
      mode_ = DriveMode::BRAKE_BEFORE_REVERSE;
      mode_start_ = now;
      // Pick reverse curvature that swings nose toward the wider side
      const double open_sign = (left_avg >= right_avg) ? 1.0 : -1.0;
      reverse_kappa_ = (consecutive_stucks_ >= 2) ? -reverse_kappa_ : (-open_sign * 0.75);
      ++consecutive_stucks_;
      last_progress_time_ = now;

      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      cmd_pub_->publish(cmd);

      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1500,
        "Güvenli ileri yay yok (%s | Ön: %.2fm) -> Fren + Geri manevra.",
        is_stuck ? "sıkışma" : "engel yakın", front_cone_min);
      return;
    }

    // 6. Execute safest forward Ackermann arc with adaptive speed
    const double clear_ratio = std::clamp(
      (best_clearance - min_safe_arc_dist_) / (max_arc_eval_dist_ - min_safe_arc_dist_), 0.0, 1.0);
    const double turn_ratio = 1.0 - 0.50 * (std::abs(best_kappa) / kMaxKappa);
    const double target_v =
      min_speed_ + (cruise_speed_ - min_speed_) * clear_ratio * turn_ratio;

    const double target_w =
      std::clamp(target_v * best_kappa, -max_angular_z_, max_angular_z_);

    smoothed_angular_z_ = 0.60 * smoothed_angular_z_ + 0.40 * target_w;

    cmd.linear.x = target_v;
    cmd.angular.z = smoothed_angular_z_;
    cmd_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Hassas Keşif | Ön: %.2fm | Yay Açıklığı: %.2fm | Sınır: %zu | v=%.2f w=%.2f",
      front_cone_min, best_clearance, frontier_count_, cmd.linear.x, cmd.angular.z);
  }

  double cruise_speed_;
  double min_speed_;
  double reverse_speed_;
  double max_angular_z_;
  double robot_safety_radius_;
  double min_safe_arc_dist_;
  double max_arc_eval_dist_;
  double emergency_front_dist_;
  double rear_stop_dist_;
  double brake_duration_sec_;
  double reverse_duration_sec_;
  double stuck_timeout_sec_;
  double stuck_min_move_m_;

  std::string map_frame_;
  std::string base_frame_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  rclcpp::Time last_frontier_query_{0, 0, RCL_ROS_TIME};
  bool has_frontier_{false};
  double frontier_bearing_{0.0};
  std::size_t frontier_count_{0};

  bool has_odom_{false};
  double last_progress_x_{0.0};
  double last_progress_y_{0.0};
  rclcpp::Time last_progress_time_{0, 0, RCL_ROS_TIME};
  int consecutive_stucks_{0};

  DriveMode mode_{DriveMode::FORWARD};
  rclcpp::Time mode_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  bool has_scan_{false};
  double scan_timeout_sec_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  double reverse_kappa_{0.75};
  double smoothed_angular_z_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AutoMapperNode>();
  rclcpp::spin(node);
  // spin() returns on Ctrl+C while the context is still valid enough to publish once.
  node->stop_robot();
  rclcpp::shutdown();
  return 0;
}
