#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
}  // namespace

class PatrolManagerNode : public rclcpp::Node
{
public:
  using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
  using GoalHandleFollow = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

  PatrolManagerNode() : Node("patrol_manager_node")
  {
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    loop_patrol_ = this->declare_parameter<bool>("loop_patrol", true);
    startup_delay_sec_ = this->declare_parameter<double>("startup_delay_sec", 3.0);
    retry_min_sec_ = this->declare_parameter<double>("retry_min_sec", 2.0);
    retry_max_sec_ = this->declare_parameter<double>("retry_max_sec", 30.0);

    const auto xs = this->declare_parameter<std::vector<double>>("waypoints_x", std::vector<double>{});
    const auto ys = this->declare_parameter<std::vector<double>>("waypoints_y", std::vector<double>{});
    const auto yaws = this->declare_parameter<std::vector<double>>("waypoints_yaw_deg", std::vector<double>{});

    if (xs.empty() || xs.size() != ys.size() || xs.size() != yaws.size()) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Geçersiz waypoint dizileri! x=%zu, y=%zu, yaw=%zu. patrol_waypoints.yaml dosyasını kontrol edin.",
        xs.size(), ys.size(), yaws.size());
    } else {
      waypoints_.reserve(xs.size());
      for (std::size_t i = 0; i < xs.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = map_frame_;
        pose.pose.position.x = xs[i];
        pose.pose.position.y = ys[i];
        pose.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaws[i] * kDegToRad);
        pose.pose.orientation = tf2::toMsg(q);
        waypoints_.push_back(pose);
      }
      RCLCPP_INFO(
        this->get_logger(),
        "PatrolManagerNode hazır | Toplam %zu otonom devriye noktası yüklendi (döngü: %s).",
        waypoints_.size(), loop_patrol_ ? "AÇIK" : "KAPALI");
    }

    action_client_ = rclcpp_action::create_client<FollowWaypoints>(this, "follow_waypoints");

    alert_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/dynamic_obstacles/alert", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data && !dynamic_alert_active_) {
          RCLCPP_WARN(
            this->get_logger(),
            "Dinamik engel uyarısı algılandı! Nav2 yerel maliyet haritası aktif kaçınma uyguluyor.");
        }
        dynamic_alert_active_ = msg->data;
      });

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/patrol/waypoint_markers", rclcpp::QoS(1).transient_local());

    publish_waypoint_markers();

    schedule_patrol(std::max(0.5, startup_delay_sec_));
  }

private:
  // One-shot (re)start on the node clock, so delays follow simulation time.
  void schedule_patrol(double delay_sec)
  {
    retry_timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(delay_sec),
      [this]() {
        retry_timer_->cancel();
        send_patrol_goal();
      });
  }

  // Exponential back-off after a failure, so a Nav2 that keeps rejecting/aborting
  // (no map, no localisation) is not hammered in a tight loop.
  void retry_after_failure(const char * why)
  {
    const double delay = std::min(
      retry_max_sec_, retry_min_sec_ * std::pow(2.0, static_cast<double>(consecutive_failures_)));
    ++consecutive_failures_;
    RCLCPP_WARN(
      this->get_logger(), "%s -> devriye %.1f s sonra yeniden denenecek (deneme %u).",
      why, delay, consecutive_failures_);
    schedule_patrol(delay);
  }

  void publish_waypoint_markers()
  {
    if (waypoints_.empty()) {
      return;
    }

    visualization_msgs::msg::MarkerArray arr;
    const auto stamp = this->now();

    visualization_msgs::msg::Marker line;
    line.header.frame_id = map_frame_;
    line.header.stamp = stamp;
    line.ns = "patrol_route";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.scale.x = 0.08;
    line.color.r = 0.38f;
    line.color.g = 0.65f;
    line.color.b = 0.98f;
    line.color.a = 0.85f;

    int marker_id = 1;
    for (std::size_t i = 0; i < waypoints_.size(); ++i) {
      const auto & wp = waypoints_[i].pose.position;
      line.points.push_back(wp);

      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = map_frame_;
      sphere.header.stamp = stamp;
      sphere.ns = "patrol_points";
      sphere.id = marker_id++;
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position = wp;
      sphere.pose.position.z = 0.15;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = 0.28;
      sphere.scale.y = 0.28;
      sphere.scale.z = 0.28;
      sphere.color.r = 0.39f;
      sphere.color.g = 0.40f;
      sphere.color.b = 0.95f;
      sphere.color.a = 0.9f;
      arr.markers.push_back(sphere);
    }

    // Close the loop visually
    line.points.push_back(waypoints_.front().pose.position);
    arr.markers.push_back(line);
    marker_pub_->publish(arr);
  }

  void send_patrol_goal()
  {
    if (waypoints_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Devriye başlatılamadı: waypoint listesi boş.");
      return;
    }

    if (!action_client_->action_server_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(), "Nav2 /follow_waypoints sunucusu henüz hazır değil, bekleniyor...");
      schedule_patrol(5.0);
      return;
    }

    FollowWaypoints::Goal goal_msg;
    const auto now_stamp = this->now();
    goal_msg.poses = waypoints_;
    for (auto & p : goal_msg.poses) {
      p.header.stamp = now_stamp;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Otonom devriye Tur #%u gönderiliyor (%zu nokta)...",
      lap_count_ + 1, goal_msg.poses.size());

    auto options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();
    options.goal_response_callback =
      [this](const GoalHandleFollow::SharedPtr & goal_handle) {
        if (!goal_handle) {
          retry_after_failure("Nav2 devriye hedefini reddetti");
        } else {
          ++lap_count_;  // a rejected goal is not a lap
          RCLCPP_INFO(this->get_logger(), "Nav2 Tur #%u hedefini kabul etti.", lap_count_);
        }
      };

    options.feedback_callback =
      [this](
        GoalHandleFollow::SharedPtr,
        const std::shared_ptr<const FollowWaypoints::Feedback> feedback) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "Tur #%u | Aktif hedef: %u / %zu",
          lap_count_, feedback->current_waypoint + 1, waypoints_.size());
      };

    options.result_callback =
      [this](const GoalHandleFollow::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED: {
              const auto missed = result.result->missed_waypoints.size();
              RCLCPP_INFO(
                this->get_logger(), "Tur #%u tamamlandı! Kaçırılan nokta sayısı: %zu",
                lap_count_, missed);
              if (missed == waypoints_.size()) {
                // Nothing was reached: treat like a failure instead of looping instantly.
                if (loop_patrol_) {retry_after_failure("Hiçbir noktaya ulaşılamadı");}
                return;
              }
              consecutive_failures_ = 0;
              if (loop_patrol_) {send_patrol_goal();}
              return;
            }
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(this->get_logger(), "Devriye iptal edildi.");
            return;
          default:
            if (loop_patrol_) {retry_after_failure("Tur yarıda kesildi (ABORTED)");}
            return;
        }
      };

    action_client_->async_send_goal(goal_msg, options);
  }

  std::string map_frame_;
  bool loop_patrol_{true};
  double startup_delay_sec_{3.0};
  bool dynamic_alert_active_{false};
  unsigned int lap_count_{0};
  unsigned int consecutive_failures_{0};
  double retry_min_sec_{2.0};
  double retry_max_sec_{30.0};
  std::vector<geometry_msgs::msg::PoseStamped> waypoints_;

  rclcpp_action::Client<FollowWaypoints>::SharedPtr action_client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr alert_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolManagerNode>());
  rclcpp::shutdown();
  return 0;
}
