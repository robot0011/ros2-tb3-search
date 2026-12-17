/// Send a NavigateToPose goal to Nav2 in the map frame.
///
/// Usage:
///   ros2 run tb3_nav send_goal X Y [YAW]
///   ros2 run tb3_nav send_goal 2.0 2.0
///   ros2 run tb3_nav send_goal 2.0 2.0 1.57
///   ros2 run tb3_nav send_goal 2.0 2.0 --yaw 1.57
///   ros2 run tb3_nav send_goal 2.0 2.0 --timeout 60
///
/// X and Y are metres in the map frame; YAW is radians (default 0 = facing +x).
/// Exit codes: 0 succeeded, 1 rejected/unavailable, 2 failed, 3 cancelled/timeout.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace
{
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

struct Options
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double timeout = 0.0;
  double server_timeout = 10.0;
};

void print_usage(std::ostream & out)
{
  out <<
    "usage: send_goal [-h] [--yaw YAW] [--timeout TIMEOUT]\n"
    "                 [--server-timeout SERVER_TIMEOUT]\n"
    "                 x y [yaw_pos]\n"
    "\n"
    "Send a NavigateToPose goal to Nav2 (map frame, metres/radians).\n"
    "\n"
    "positional arguments:\n"
    "  x                     goal x in map frame (m)\n"
    "  y                     goal y in map frame (m)\n"
    "  yaw_pos               optional goal yaw in radians (same as --yaw)\n"
    "\n"
    "options:\n"
    "  -h, --help            show this help message and exit\n"
    "  --yaw YAW             goal yaw in radians (default 0)\n"
    "  --timeout TIMEOUT     cancel the goal after this many seconds\n"
    "                        (0 = wait forever)\n"
    "  --server-timeout SERVER_TIMEOUT\n"
    "                        seconds to wait for the action server (default 10)\n";
}

bool parse_double(const std::string & text, double & value)
{
  try {
    size_t used = 0;
    const double parsed = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(parsed)) {
      return false;
    }
    value = parsed;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

bool parse_args(
  int argc, char ** argv, Options & options, bool & show_help,
  std::string & error)
{
  show_help = false;
  std::vector<std::string> positional;
  bool yaw_flag_set = false;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      show_help = true;
      return true;
    }

    std::string key = arg;
    std::string inline_value;
    const auto equals = arg.find('=');
    if (arg.rfind("--", 0) == 0 && equals != std::string::npos) {
      key = arg.substr(0, equals);
      inline_value = arg.substr(equals + 1);
    }

    auto take_value = [&](std::string & out) -> bool {
      if (!inline_value.empty()) {
        out = inline_value;
        return true;
      }
      if (i + 1 >= argc) {
        return false;
      }
      out = argv[++i];
      return true;
    };

    if (key == "--yaw" || key == "--timeout" || key == "--server-timeout") {
      std::string value;
      if (!take_value(value)) {
        error = "argument " + key + ": expected one argument";
        return false;
      }
      double parsed = 0.0;
      if (!parse_double(value, parsed)) {
        error = "argument " + key + ": invalid float value: '" + value + "'";
        return false;
      }
      if (key == "--yaw") {
        options.yaw = parsed;
        yaw_flag_set = true;
      } else if (key == "--timeout") {
        options.timeout = parsed;
      } else {
        options.server_timeout = parsed;
      }
      continue;
    }

    if (arg.rfind("--", 0) == 0) {
      error = "unrecognized arguments: " + arg;
      return false;
    }
    positional.push_back(arg);
  }

  if (positional.size() < 2 || positional.size() > 3) {
    error = "the following arguments are required: x, y" +
      std::string(positional.size() > 3 ? " (too many positional arguments)" : "");
    return false;
  }
  if (!parse_double(positional[0], options.x)) {
    error = "argument x: invalid float value: '" + positional[0] + "'";
    return false;
  }
  if (!parse_double(positional[1], options.y)) {
    error = "argument y: invalid float value: '" + positional[1] + "'";
    return false;
  }
  if (positional.size() == 3) {
    if (yaw_flag_set) {
      error = "provide yaw either as positional argument or --yaw, not both";
      return false;
    }
    if (!parse_double(positional[2], options.yaw)) {
      error = "argument yaw_pos: invalid float value: '" + positional[2] + "'";
      return false;
    }
  }
  return true;
}

std::string goal_id_prefix(const rclcpp_action::GoalUUID & uuid)
{
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (size_t i = 0; i < 6 && i < uuid.size(); ++i) {
    out << std::setw(2) << static_cast<int>(uuid[i]);
  }
  return out.str();
}

}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  bool show_help = false;
  std::string parse_error;
  if (!parse_args(argc, argv, options, show_help, parse_error)) {
    std::cerr << "send_goal: error: " << parse_error << "\n";
    print_usage(std::cerr);
    return 2;
  }
  if (show_help) {
    print_usage(std::cout);
    return 0;
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("send_goal");
  auto client = rclcpp_action::create_client<NavigateToPose>(
    node, "navigate_to_pose");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  const auto wait_start = std::chrono::steady_clock::now();
  const auto server_wait = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(std::max(0.0, options.server_timeout)));
  while (!client->action_server_is_ready() &&
    std::chrono::steady_clock::now() - wait_start < server_wait)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!client->action_server_is_ready()) {
    std::cerr <<
      "navigate_to_pose action server is not available. Is nav.launch.py running?\n";
    rclcpp::shutdown();
    return 1;
  }

  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = options.x;
  goal.pose.pose.position.y = options.y;
  goal.pose.pose.position.z = 0.0;
  goal.pose.pose.orientation.z = std::sin(options.yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(options.yaw / 2.0);

  auto last_log = std::chrono::steady_clock::time_point{};
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions send_options;
  send_options.feedback_callback =
    [&last_log](
    GoalHandle::SharedPtr /*goal_handle*/,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      const auto now = std::chrono::steady_clock::now();
      if (last_log.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_log).count() < 1.0)
      {
        return;
      }
      last_log = now;
      std::cout << std::fixed << std::setprecision(2)
                << "  feedback: distance_remaining="
                << feedback->distance_remaining
                << " m, recoveries=" << feedback->number_of_recoveries
                << "\n" << std::flush;
    };

  std::cout << std::fixed << std::setprecision(2)
            << "Sending NavigateToPose goal: x=" << options.x
            << " y=" << options.y
            << " yaw=" << options.yaw << " rad\n" << std::flush;

  auto send_future = client->async_send_goal(goal, send_options);
  if (executor.spin_until_future_complete(send_future) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    std::cerr << "Failed to get goal response\n";
    rclcpp::shutdown();
    return 2;
  }

  GoalHandle::SharedPtr goal_handle;
  try {
    goal_handle = send_future.get();
  } catch (const std::exception & exc) {
    std::cerr << "Failed to send goal: " << exc.what() << "\n";
    rclcpp::shutdown();
    return 2;
  }
  if (!goal_handle) {
    std::cerr << "Goal rejected by Nav2.\n";
    rclcpp::shutdown();
    return 1;
  }

  std::cout << "Goal accepted (id="
            << goal_id_prefix(goal_handle->get_goal_id()) << ")\n" << std::flush;

  auto result_future = client->async_get_result(goal_handle);
  const bool has_deadline = options.timeout > 0.0;
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(options.timeout));
  bool timed_out = false;
  while (result_future.wait_for(std::chrono::seconds(0)) !=
    std::future_status::ready)
  {
    if (!rclcpp::ok()) {
      rclcpp::shutdown();
      return 2;
    }
    if (has_deadline && std::chrono::steady_clock::now() >= deadline) {
      timed_out = true;
      std::cout << "Goal timed out after " << std::fixed << std::setprecision(1)
                << options.timeout << " s, cancelling...\n" << std::flush;
      auto cancel_future = client->async_cancel_goal(goal_handle);
      executor.spin_until_future_complete(cancel_future, std::chrono::seconds(2));
      break;
    }
    executor.spin_until_future_complete(
      result_future, std::chrono::milliseconds(100));
  }

  if (timed_out) {
    std::cerr << "Goal cancelled (timeout).\n";
    rclcpp::shutdown();
    return 3;
  }

  rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult wrapped;
  try {
    wrapped = result_future.get();
  } catch (const std::exception & exc) {
    std::cerr << "Failed to get goal result: " << exc.what() << "\n";
    rclcpp::shutdown();
    return 2;
  }

  int exit_code = 2;
  if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
    std::cout << "Goal finished with status: SUCCEEDED\n";
    exit_code = 0;
  } else if (wrapped.code == rclcpp_action::ResultCode::CANCELED) {
    std::cerr << "Goal finished with status: CANCELED\n";
    exit_code = 3;
  } else {
    std::string status_name = "UNKNOWN";
    if (wrapped.code == rclcpp_action::ResultCode::ABORTED) {
      status_name = "ABORTED";
    } else if (wrapped.code != rclcpp_action::ResultCode::UNKNOWN) {
      status_name = std::to_string(static_cast<int>(wrapped.code));
    }
    const int error_code =
      wrapped.result ? static_cast<int>(wrapped.result->error_code) : 0;
    std::cerr << "Goal finished with status: " << status_name
              << " (error_code=" << error_code << ")\n";
    exit_code = 2;
  }

  rclcpp::shutdown();
  return exit_code;
}
