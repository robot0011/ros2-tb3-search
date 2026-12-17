#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/empty.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

// Wrap an angle into [-pi, pi] so "straight ahead" is always near zero.
double wrap_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}
}  // namespace

/// \brief Safety gate between teleop and the diff-drive plugin.
///
/// Teleop (Gazebo GUI panel or teleop_twist_keyboard) publishes to
/// /cmd_vel_raw, and Nav2 publishes to /cmd_vel_nav. This node forwards the
/// active command to /cmd_vel at 20 Hz, but drops any forward motion while the
/// LiDAR sees an obstacle in a narrow front sector.
///
/// Command sources:
/// - Teleop is latched (single-message teleop tools keep moving until they
///   send zero) until Nav2 takes over or /robot_reset clears it.
/// - Nav2 owns the motors while its commands keep arriving (< nav_timeout);
///   when the controller stops publishing the gate outputs zero instead of
///   falling back to an old teleop command.
///
/// Republishing at a fixed rate matters: teleop_twist_keyboard sends a single
/// message per key press, while the Gazebo diff-drive plugin keeps the last
/// target velocity until a new one arrives. Without the timer the guard would
/// never get a chance to stop a robot that was already rolling toward a wall.
///
/// Why stop at all: the diff-drive plugin controls wheel *velocity*. If the
/// robot keeps pushing a wall, the wheels spin in place and wheel odometry runs
/// away (several meters of "drift"), which drags the SLAM map with it.
///
/// Turning and reversing are always allowed, so the robot can back out of a
/// corner. A small hysteresis band avoids chatter at the trigger distance.
class CmdVelGuard : public rclcpp::Node
{
public:
  CmdVelGuard()
  : Node("cmd_vel_guard")
  {
    stop_distance_ = this->declare_parameter("stop_distance", 0.30);
    clear_distance_ = this->declare_parameter("clear_distance", 0.42);
    front_half_angle_ = this->declare_parameter("front_half_angle", 0.6);
    scan_timeout_ = this->declare_parameter("scan_timeout", 1.0);
    nav_timeout_ = this->declare_parameter("nav_timeout", 0.5);

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    raw_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_raw", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {this->on_raw(*msg);});

    nav_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_nav", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {this->on_nav(*msg);});

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {this->on_scan(*msg);});

    reset_sub_ = this->create_subscription<std_msgs::msg::Empty>(
      "/robot_reset", 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {this->on_reset();});

    control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() {this->publish_safe_cmd();});

    RCLCPP_INFO(
      this->get_logger(),
      "cmd_vel_guard: stop forward motion when an obstacle is closer than "
      "%.2f m in a +/-%.0f deg front sector",
      stop_distance_, front_half_angle_ * 180.0 / kPi);
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan & msg)
  {
    double closest = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg.ranges.size(); ++i) {
      const double angle = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
      if (std::abs(wrap_angle(angle)) > front_half_angle_) {
        continue;
      }
      const double range = msg.ranges[i];
      if (!std::isfinite(range) || range < msg.range_min || range > msg.range_max) {
        continue;
      }
      closest = std::min(closest, range);
    }
    front_distance_ = closest;
    last_scan_ = std::chrono::steady_clock::now();
    have_scan_ = true;
  }

  void on_raw(const geometry_msgs::msg::Twist & raw)
  {
    raw_cmd_ = raw;
    source_ = Source::kTeleop;
    have_cmd_ = true;
  }

  void on_nav(const geometry_msgs::msg::Twist & nav)
  {
    nav_cmd_ = nav;
    nav_stamp_ = std::chrono::steady_clock::now();
    source_ = Source::kNav;
    have_cmd_ = true;
  }

  void on_reset()
  {
    // The robot was respawned: the commands belong to the old robot. Latch
    // zero for both sources so the fresh DiffDrive plugin stays still.
    raw_cmd_ = geometry_msgs::msg::Twist();
    nav_cmd_ = geometry_msgs::msg::Twist();
    source_ = Source::kTeleop;
    have_cmd_ = true;
    blocked_ = false;
  }

  void publish_safe_cmd()
  {
    if (!have_cmd_) {
      return;  // no teleop or Nav2 command yet: stay quiet
    }

    const bool scan_fresh = have_scan_ &&
      (std::chrono::steady_clock::now() - last_scan_) <
      std::chrono::duration<double>(scan_timeout_);

    if (!scan_fresh) {
      if (!warned_no_scan_) {
        warned_no_scan_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "No fresh /scan yet, forwarding teleop without obstacle checking");
      }
    } else if (warned_no_scan_) {
      warned_no_scan_ = false;
      RCLCPP_INFO(this->get_logger(), "/scan received, obstacle checking enabled");
    }

    // Hysteresis: block below stop_distance_, only clear again above
    // clear_distance_, so the robot does not stutter at the threshold.
    const bool blocked = scan_fresh &&
      (blocked_ ? front_distance_ < clear_distance_ : front_distance_ < stop_distance_);

    if (blocked && !blocked_) {
      RCLCPP_WARN(
        this->get_logger(), "Obstacle at %.2f m: forward motion blocked", front_distance_);
    }
    blocked_ = blocked;

    geometry_msgs::msg::Twist cmd;
    if (source_ == Source::kNav) {
      const auto nav_age = std::chrono::steady_clock::now() - nav_stamp_;
      if (nav_age < std::chrono::duration<double>(nav_timeout_)) {
        cmd = nav_cmd_;
      }
      // Else zero: the controller stopped publishing (goal reached/cancelled)
      // and must not resume an older latched teleop command.
    } else {
      cmd = raw_cmd_;
    }
    if (blocked && cmd.linear.x > 0.0) {
      cmd.linear.x = 0.0;
    }
    cmd_pub_->publish(cmd);
  }

  enum class Source {kTeleop, kNav};

  // Parameters
  double stop_distance_{0.30};
  double clear_distance_{0.42};
  double front_half_angle_{0.6};
  double scan_timeout_{1.0};
  double nav_timeout_{0.5};

  // State
  geometry_msgs::msg::Twist raw_cmd_;
  geometry_msgs::msg::Twist nav_cmd_;
  Source source_{Source::kTeleop};
  std::chrono::steady_clock::time_point nav_stamp_{};
  bool have_cmd_{false};
  double front_distance_{std::numeric_limits<double>::infinity()};
  bool blocked_{false};
  bool have_scan_{false};
  bool warned_no_scan_{false};
  std::chrono::steady_clock::time_point last_scan_{};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr raw_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CmdVelGuard>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
