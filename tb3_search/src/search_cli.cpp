/// Command-line front end for tb3_search/search_node.
///
///   ros2 run tb3_search search_cli cari kotak merah
///   ros2 run tb3_search search_cli stop
///
/// Publishes ``{"text": "<args>"}`` on /search_command and prints the mission
/// state transitions from /search_status until a terminal state is reached.
/// Exit codes: 0 found, 1 not found, 2 invalid command/error/timeout,
/// 3 canceled.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  if (argc < 2) {
    std::cerr << "usage: search_cli <text...>\n"
              << "  e.g. search_cli cari kotak merah\n"
              << "       search_cli stop\n";
    rclcpp::shutdown();
    return 2;
  }

  std::string text;
  for (int i = 1; i < argc; ++i) {
    if (i > 1) {
      text += ' ';
    }
    text += argv[i];
  }

  std::string lowered = text;
  std::transform(
    lowered.begin(), lowered.end(), lowered.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  const bool stop_request =
    lowered.find("stop") != std::string::npos ||
    lowered.find("batal") != std::string::npos ||
    lowered.find("berhenti") != std::string::npos ||
    lowered.find("cancel") != std::string::npos;
  const std::string expected_command = stop_request ? "stop" : text;

  auto node = std::make_shared<rclcpp::Node>("search_cli");
  auto pub = node->create_publisher<std_msgs::msg::String>("/search_command", 10);

  std::string last_state = "";
  bool saw_active = false;
  nlohmann::json status;
  auto sub = node->create_subscription<std_msgs::msg::String>(
    "/search_status", 10,
    [&](const std_msgs::msg::String & msg) {
      try {
        status = nlohmann::json::parse(msg.data);
      } catch (const std::exception &) {
        return;
      }
      if (status.value("command", "") != expected_command &&
        !(saw_active && status.value("state", "") == "canceled"))
      {
        return;  // status from an earlier mission, before our command ran
      }
      const std::string state = status.value("state", "");
      if (state != last_state) {
        last_state = state;
        std::cout << "[" << state << "] "
                  << status.value("message", "") << std::endl;
        if (status.contains("visited_rooms")) {
          // reserved for future status fields
        }
      }
    });

  // Give rosbridge/discovery a moment, then send the command. Republish a
  // few times in case the node's subscription is still being matched.
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  const auto start = std::chrono::steady_clock::now();
  auto last_send = start - std::chrono::seconds(1);
  int exit_code = 2;

  while (rclcpp::ok()) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - start).count();
    const double since_send = std::chrono::duration<double>(now - last_send).count();

    if (!saw_active && since_send > 0.4) {
      std_msgs::msg::String cmd;
      cmd.data = nlohmann::json{{"text", text}}.dump();
      pub->publish(cmd);
      last_send = now;
    }

    rclcpp::spin_some(node);

    if (last_state == "navigating" || last_state == "spinning") {
      saw_active = true;
    }
    if (!saw_active && last_state == "error" && elapsed > 2.0 &&
      status.value("command", "") == text)
    {
      exit_code = 2;
      break;
    }
    if (!saw_active && last_state == "canceled" && elapsed > 2.0 &&
      status.value("command", "") == "stop")
    {
      exit_code = 3;
      break;
    }
    const bool terminal =
      last_state == "found" || last_state == "not_found" ||
      last_state == "canceled" || last_state == "error";
    if (saw_active && terminal) {
      if (last_state == "found") {
        exit_code = 0;
        if (status.contains("found") && !status["found"].is_null()) {
          const auto & found = status["found"];
          std::cout << "found: " << found.value("color", "") << " "
                    << found.value("shape", "") << " in room "
                    << found.value("room", "") << " (confidence "
                    << found.value("confidence", 0.0) << ", bearing "
                    << found.value("bearing_deg", 0.0) << " deg)\n";
        }
      } else if (last_state == "not_found") {
        exit_code = 1;
      } else if (last_state == "canceled") {
        exit_code = 3;
      } else {
        exit_code = 2;
      }
      break;
    }

    if (elapsed > 240.0) {
      std::cerr << "search_cli: timeout waiting for mission result\n";
      exit_code = 2;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  rclcpp::shutdown();
  return exit_code;
}
