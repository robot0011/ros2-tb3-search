/// Reset the simulated TurtleBot3 without restarting Gazebo.
///
/// Press ``r`` anywhere in the Gazebo window, or call ``/reset_robot``:
///
///     ros2 service call /reset_robot std_srvs/srv/Trigger "{}"
///
/// The node deletes the robot model from the world and spawns the stock
/// TurtleBot3 ``model.sdf`` again at the spawn pose, so the pose, odometry and
/// TF all start from zero while the Gazebo window, RViz and the bridges keep
/// running.

#include <chrono>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_gz_interfaces/msg/entity.hpp"
#include "ros_gz_interfaces/srv/delete_entity.hpp"
#include "ros_gz_interfaces/srv/spawn_entity.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
constexpr int kKeyR = 'r';
constexpr int kKeyShiftR = 'R';
}  // namespace

class ResetOnKey : public rclcpp::Node
{
public:
  ResetOnKey()
  : rclcpp::Node("reset_on_key")
  {
    model_ = declare_parameter<std::string>("model_name", "waffle_pi");
    const std::string world = declare_parameter<std::string>("world", "tb3_world");
    const std::string sdf_file = declare_parameter<std::string>("sdf_file", "");
    spawn_x_ = declare_parameter<double>("spawn_x", 0.0);
    spawn_y_ = declare_parameter<double>("spawn_y", 0.0);
    spawn_z_ = declare_parameter<double>("spawn_z", 0.01);
    cooldown_ = declare_parameter<double>("cooldown", 1.5);

    spawn_pose_.position.x = spawn_x_;
    spawn_pose_.position.y = spawn_y_;
    spawn_pose_.position.z = spawn_z_;
    spawn_pose_.orientation.w = 1.0;

    // The TurtleBot3 model is an SDF file (URDF is only for RViz/TF), so
    // read the exact same model.sdf that the launch file spawns.
    if (!sdf_file.empty()) {
      std::ifstream input(sdf_file, std::ios::in | std::ios::binary);
      if (!input) {
        RCLCPP_ERROR(
          get_logger(), "Cannot read SDF file %s", sdf_file.c_str());
      } else {
        std::ostringstream buffer;
        buffer << input.rdbuf();
        sdf_ = buffer.str();
      }
    }

    key_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/keyboard/keypress", 10,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {
        if (msg->data == kKeyR || msg->data == kKeyShiftR) {
          request_reset("key \"r\"");
        }
      });

    // Tell odom_fusion to reinitialize its IMU-based heading after respawn.
    reset_event_pub_ = create_publisher<std_msgs::msg::Empty>("/robot_reset", 10);
    // Stop the latched guard command before respawning so the new robot
    // starts at rest.
    raw_cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_raw", 10);

    delete_client_ = create_client<ros_gz_interfaces::srv::DeleteEntity>(
      "/world/" + world + "/remove/blocking");
    spawn_client_ = create_client<ros_gz_interfaces::srv::SpawnEntity>(
      "/world/" + world + "/create/blocking");
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/reset_robot",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        on_reset_service(request, response);
      });

    RCLCPP_INFO(
      get_logger(),
      "Robot reset ready: press 'r' in the Gazebo window (model '%s').",
      model_.c_str());
  }

private:
  void on_reset_service(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    const bool started = request_reset("service /reset_robot");
    response->success = started;
    response->message = started
      ? "Respawning " + model_
      : "Reset already running or not ready";
  }

  bool request_reset(const std::string & source)
  {
    const double now_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (busy_) {
      RCLCPP_DEBUG(
        get_logger(), "Reset from %s ignored: already in progress", source.c_str());
      return false;
    }
    if (now_s - last_reset_ < cooldown_) {
      RCLCPP_DEBUG(
        get_logger(), "Reset from %s ignored: cooling down", source.c_str());
      return false;
    }
    if (sdf_.empty()) {
      RCLCPP_WARN(
        get_logger(), "sdf_file parameter missing or unreadable, cannot reset");
      return false;
    }
    if (!delete_client_->service_is_ready() || !spawn_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Gazebo remove/create services are not ready");
      return false;
    }

    busy_ = true;
    last_reset_ = now_s;
    RCLCPP_INFO(get_logger(), "Resetting %s (%s)", model_.c_str(), source.c_str());
    raw_cmd_pub_->publish(geometry_msgs::msg::Twist{});

    auto request =
      std::make_shared<ros_gz_interfaces::srv::DeleteEntity::Request>();
    request->entity.name = model_;
    request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
    try {
      delete_client_->async_send_request(
        request,
        [this](rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedFuture future) {
          on_deleted(future);
        });
    } catch (const std::exception & exc) {
      busy_ = false;
      RCLCPP_ERROR(get_logger(), "Failed to remove %s: %s", model_.c_str(), exc.what());
      return false;
    }
    return true;
  }

  void on_deleted(
    rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedFuture future)
  {
    std::shared_ptr<ros_gz_interfaces::srv::DeleteEntity::Response> response;
    try {
      response = future.get();
    } catch (const std::exception & exc) {
      busy_ = false;
      RCLCPP_ERROR(get_logger(), "Failed to remove %s: %s", model_.c_str(), exc.what());
      return;
    }

    if (!response->success) {
      RCLCPP_WARN(
        get_logger(), "Gazebo could not remove %s; spawning anyway", model_.c_str());
    }

    auto request =
      std::make_shared<ros_gz_interfaces::srv::SpawnEntity::Request>();
    request->entity_factory.name = model_;
    request->entity_factory.sdf = sdf_;
    request->entity_factory.pose = spawn_pose_;
    request->entity_factory.relative_to = "world";
    try {
      spawn_client_->async_send_request(
        request,
        [this](rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedFuture spawn_future) {
          on_spawned(spawn_future);
        });
    } catch (const std::exception & exc) {
      busy_ = false;
      RCLCPP_ERROR(get_logger(), "Failed to spawn %s: %s", model_.c_str(), exc.what());
    }
  }

  void on_spawned(
    rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedFuture future)
  {
    busy_ = false;
    std::shared_ptr<ros_gz_interfaces::srv::SpawnEntity::Response> response;
    try {
      response = future.get();
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(get_logger(), "Failed to spawn %s: %s", model_.c_str(), exc.what());
      return;
    }

    if (response->success) {
      reset_event_pub_->publish(std_msgs::msg::Empty{});
      RCLCPP_INFO(
        get_logger(), "%s is back at the spawn pose (odom reset).", model_.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Gazebo refused to spawn %s", model_.c_str());
    }
  }

  std::string model_;
  double spawn_x_ = 0.0;
  double spawn_y_ = 0.0;
  double spawn_z_ = 0.01;
  double cooldown_ = 1.5;
  geometry_msgs::msg::Pose spawn_pose_;
  std::string sdf_;

  bool busy_ = false;
  double last_reset_ = -1e9;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr key_sub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr reset_event_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr raw_cmd_pub_;
  rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedPtr delete_client_;
  rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedPtr spawn_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ResetOnKey>());
  rclcpp::shutdown();
  return 0;
}
