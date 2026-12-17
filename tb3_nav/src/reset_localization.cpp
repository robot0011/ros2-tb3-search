/// Re-seed AMCL at the spawn pose whenever tb3_sim respawns the robot.
///
/// ``reset_on_key`` respawns the robot at the origin and resets odometry, but
/// a running Nav2 stack would keep its old map pose. This node listens for the
/// same ``/robot_reset`` event and publishes an initial pose to
/// ``/initialpose``, so pressing ``r`` while Nav2 is running brings
/// localization back in sync.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"

class ResetLocalization : public rclcpp::Node
{
public:
  ResetLocalization()
  : rclcpp::Node("reset_localization")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    spawn_x_ = declare_parameter<double>("spawn_x", 0.0);
    spawn_y_ = declare_parameter<double>("spawn_y", 0.0);
    spawn_yaw_ = declare_parameter<double>("spawn_yaw", 0.0);
    // Small variance around the known spawn pose.
    cov_xy_ = declare_parameter<double>("cov_xy", 0.01);
    cov_yaw_ = declare_parameter<double>("cov_yaw", 0.005);

    initial_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10);
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      "robot_reset", 10,
      [this](const std_msgs::msg::Empty::SharedPtr /*msg*/) {
        pending_ = true;
        // Give odom_fusion a moment to publish the fresh
        // odom -> base_footprint transform before AMCL converts the map pose
        // using it.
        pending_until_ = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(350);
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() { publish_if_pending(); });

    RCLCPP_INFO(
      get_logger(),
      "reset_localization: will re-seed AMCL at the spawn pose on /robot_reset");
  }

private:
  void publish_if_pending()
  {
    if (!pending_ || std::chrono::steady_clock::now() < pending_until_) {
      return;
    }
    pending_ = false;

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = map_frame_;
    // Slightly in the past so the lookup uses the fresh odom TF published
    // after the respawn instead of extrapolating past the latest TF sample.
    msg.header.stamp = now() - rclcpp::Duration::from_seconds(0.1);
    msg.pose.pose.position.x = spawn_x_;
    msg.pose.pose.position.y = spawn_y_;
    msg.pose.pose.orientation.z = std::sin(spawn_yaw_ / 2.0);
    msg.pose.pose.orientation.w = std::cos(spawn_yaw_ / 2.0);
    msg.pose.covariance.fill(0.0);
    msg.pose.covariance[0] = cov_xy_;
    msg.pose.covariance[7] = cov_xy_;
    msg.pose.covariance[35] = cov_yaw_;
    initial_pose_pub_->publish(msg);
    RCLCPP_INFO(
      get_logger(),
      "reset_localization: AMCL re-seeded at (%.2f, %.2f, %.2f)",
      spawn_x_, spawn_y_, spawn_yaw_);
  }

  std::string map_frame_;
  double spawn_x_ = 0.0;
  double spawn_y_ = 0.0;
  double spawn_yaw_ = 0.0;
  double cov_xy_ = 0.01;
  double cov_yaw_ = 0.005;

  bool pending_ = false;
  std::chrono::steady_clock::time_point pending_until_{};

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ResetLocalization>());
  rclcpp::shutdown();
  return 0;
}
