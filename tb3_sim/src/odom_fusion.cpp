#include <algorithm>
#include <cmath>
#include <cstdint>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/empty.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace
{
double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

/// \brief Publishes drift-free odometry for SLAM/Nav2.
///
/// The Gazebo DiffDrive plugin integrates wheel *joint* motion into /odom and
/// odom -> base_footprint. On a stop command the controller zeroes the wheel
/// velocities immediately, but the simulated Waffle Pi body keeps rotating for
/// a moment (measured: +40 deg of heading at 1.8 rad/s). Wheel odometry misses
/// that coast, so a scan taken just after a spin is transformed with a stale
/// heading and slam_toolbox shears the map.
///
/// This node integrates the wheel linear velocity along the Waffle Pi IMU
/// heading (orientation is simulated from the true body pose; angular velocity
/// is used for the twist) and ignores the plugin's wheel-yaw pose, which also
/// drifts on in-place turns. It republishes /odom and the odom ->
/// base_footprint TF from the fused state. The gz /tf bridge is therefore
/// disabled in ros_gz_bridge.yaml to avoid a duplicate publisher.
class OdomFusion : public rclcpp::Node
{
public:
  OdomFusion()
  : Node("odom_fusion")
  {
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    spawn_x_ = this->declare_parameter<double>("spawn_x", 0.0);
    spawn_y_ = this->declare_parameter<double>("spawn_y", 0.0);
    spawn_yaw_ = this->declare_parameter<double>("spawn_yaw", 0.0);

    wheel_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_wheel", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {this->on_wheel_odom(*msg);});

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {this->on_imu(*msg);});

    reset_sub_ = this->create_subscription<std_msgs::msg::Empty>(
      "/robot_reset", 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {this->on_reset();});

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    RCLCPP_INFO(
      this->get_logger(),
      "odom_fusion: /odom_wheel twist + IMU heading -> /odom and %s -> %s TF",
      odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    imu_yaw_ = yaw_from_quaternion(msg.orientation);
    imu_ang_z_ = msg.angular_velocity.z;
    have_imu_ = true;
  }

  void on_reset()
  {
    // After a respawn the old IMU samples are stale; fall back to fresh wheel
    // yaw until the newly spawned robot publishes an IMU sample. Start from the
    // known spawn pose instead of re-seeding from the plugin pose: a queued
    // sample from the removed robot can arrive after /robot_reset and would
    // otherwise leave the fused odom stuck at the pre-reset position.
    have_imu_ = false;
    yaw_ = spawn_yaw_;
    x_ = spawn_x_;
    y_ = spawn_y_;
    last_stamp_ns_ = 0;
    resync_ = false;
    reset_stamp_ns_ = this->now().nanoseconds();
    RCLCPP_INFO(this->get_logger(), "odom_fusion: reset requested, reinitializing odometry");
  }

  void on_wheel_odom(const nav_msgs::msg::Odometry & msg)
  {
    const double wheel_yaw = yaw_from_quaternion(msg.pose.pose.orientation);
    const auto stamp = msg.header.stamp;
    const int64_t stamp_ns = rclcpp::Time(stamp).nanoseconds();

    // Ignore samples stamped before /robot_reset: they belong to the removed
    // robot and can still be queued in the bridge when the respawn fires.
    if (reset_stamp_ns_ != 0) {
      if (stamp_ns <= reset_stamp_ns_) {
        return;
      }
      reset_stamp_ns_ = 0;
    }

    // IMU orientation is the true body heading in simulation. Fall back to
    // wheel yaw before the first IMU sample (or if the IMU is unavailable).
    yaw_ = have_imu_ ? imu_yaw_ : wheel_yaw;

    // Integrate the wheel *twist* along the IMU heading instead of copying the
    // plugin's pose x/y. The DiffDrive plugin integrates its pose with its own
    // wheel-derived yaw, which drifts during in-place turns (the same coast /
    // slip it has on rotation); after a few 180 deg turns that heading error
    // rotates every straight leg and the copied x/y ends up ~1 m off the real
    // pose even though the robot never touched anything. Wheel linear velocity
    // in the body frame + true IMU heading does not have that failure mode.
    if (resync_) {
      // First sample after startup: adopt the plugin pose once.
      x_ = msg.pose.pose.position.x;
      y_ = msg.pose.pose.position.y;
      resync_ = false;
    } else if (last_stamp_ns_ != 0) {
      // last_stamp_ns_ == 0 is the first fresh sample after /robot_reset:
      // keep the spawn pose and only start integrating from the next one.
      const double dt =
        std::clamp(static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9, 0.0, 0.2);
      const double v = msg.twist.twist.linear.x;
      x_ += v * std::cos(yaw_) * dt;
      y_ += v * std::sin(yaw_) * dt;
    }
    last_stamp_ns_ = stamp_ns;

    nav_msgs::msg::Odometry fused;
    fused.header.stamp = stamp;
    fused.header.frame_id = odom_frame_;
    fused.child_frame_id = base_frame_;
    fused.pose.pose.position.x = x_;
    fused.pose.pose.position.y = y_;
    fused.pose.pose.position.z = msg.pose.pose.position.z;
    fused.pose.pose.orientation.z = std::sin(yaw_ * 0.5);
    fused.pose.pose.orientation.w = std::cos(yaw_ * 0.5);
    fused.pose.covariance = msg.pose.covariance;
    fused.twist = msg.twist;
    if (have_imu_) {
      fused.twist.twist.angular.z = imu_ang_z_;
    }
    odom_pub_->publish(fused);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.translation.z = msg.pose.pose.position.z;
    tf.transform.rotation = fused.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  std::string odom_frame_;
  std::string base_frame_;

  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double imu_yaw_{0.0};
  double imu_ang_z_{0.0};
  int64_t last_stamp_ns_{0};
  int64_t reset_stamp_ns_{0};
  double spawn_x_{0.0};
  double spawn_y_{0.0};
  double spawn_yaw_{0.0};

  bool have_imu_{false};
  bool resync_{true};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomFusion>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
