/// Deterministic object search mission manager.
///
/// Accepts a target command on ``/search_command`` (JSON) and runs a
/// room-by-room search:
///   1. drive to the room viewpoint with Nav2 NavigateToPose,
///   2. spin 360 degrees while tb3_perception reports detections,
///   3. record every detection in a small semantic memory,
///   4. stop on a target match, or continue to the next room / not_found.
///
/// Commands (JSON on ``/search_command``):
///   {"action": "search", "target": "box_a"}   (box_b / box_c)
///   {"action": "stop"}
/// Raw target ids/shorthands (box_a, A, Box A) and stop aliases are also
/// accepted for CLI convenience. Targets and their colour/shape identities
/// are configured in rooms.yaml.
///
/// Status is published as JSON on ``/search_status`` (2 Hz + transitions),
/// including the target catalog for the dashboard buttons.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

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

std::string to_lower(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return text;
}

std::string normalize_key(const std::string & text)
{
  std::string out;
  out.reserve(text.size());
  for (unsigned char c : text) {
    if (std::isalnum(c)) {
      out.push_back(static_cast<char>(std::tolower(c)));
    }
  }
  return out;
}

std::string trimmed(const std::string & text)
{
  const auto start = text.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    return "";
  }
  const auto end = text.find_last_not_of(" \t\r\n");
  return text.substr(start, end - start + 1);
}

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace

struct Room
{
  std::string name;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct Target
{
  std::string id;
  std::string label;
  std::string color;
  std::string shape;  // empty or "any" = any shape
};

struct MemoryEntry
{
  std::string room;
  std::string color;
  std::string shape;
  double confidence = 0.0;
  double bearing_deg = 0.0;
  double pose_x = 0.0;
  double pose_y = 0.0;
  double pose_yaw = 0.0;
  int count = 0;
  double last_seen = 0.0;
};

class SearchNode : public rclcpp::Node
{
public:
  SearchNode()
  : Node("tb3_search"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    load_rooms();
    load_targets();
    spin_angular_speed_ = declare_parameter<double>("spin_angular_speed", 0.8);
    skip_distance_ = declare_parameter<double>("skip_distance", 0.25);
    spin_timeout_ = declare_parameter<double>("spin_timeout", 15.0);
    nav_timeout_ = declare_parameter<double>("nav_timeout", 60.0);
    min_confidence_ = declare_parameter<double>("min_confidence", 0.50);
    message_ = "Siap. Pilih target: " + target_list_string();

    status_pub_ = create_publisher<std_msgs::msg::String>("/search_status", 10);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 10);

    command_sub_ = create_subscription<std_msgs::msg::String>(
      "/search_command", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {on_command(msg->data);});
    detections_sub_ = create_subscription<std_msgs::msg::String>(
      "/perception/detections", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {on_detections(msg->data);});

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(
      this, "/navigate_to_pose");

    control_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {on_control_tick();});
    status_timer_ = create_wall_timer(
      std::chrono::milliseconds(500),
      [this]() {publish_status();});

    RCLCPP_INFO(
      get_logger(),
      "tb3_search ready: %zu rooms [%s], targets [%s], listen on "
      "/search_command, status on /search_status",
      rooms_.size(), room_list_string().c_str(), target_list_string().c_str());
  }

private:
  enum class State {kIdle, kNavigating, kSpinning, kFound, kNotFound, kCanceled, kError};
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void load_rooms()
  {
    auto names = declare_parameter<std::vector<std::string>>(
      "room_names", {"main", "meeting", "manager", "storage", "pantry"});
    auto xs = declare_parameter<std::vector<double>>(
      "room_x", {0.0, -3.75, 3.9, 3.55, -3.95});
    auto ys = declare_parameter<std::vector<double>>(
      "room_y", {0.0, 2.9, 2.75, -2.95, -2.6});
    auto yaws = declare_parameter<std::vector<double>>(
      "room_yaw", {0.0, 1.5708, 1.5708, -1.5708, -1.5708});
    const size_t n = std::min({names.size(), xs.size(), ys.size(), yaws.size()});
    if (n == 0) {
      RCLCPP_ERROR(get_logger(), "No rooms configured; search disabled");
      return;
    }
    if (names.size() != xs.size() || names.size() != ys.size() ||
      names.size() != yaws.size())
    {
      RCLCPP_WARN(
        get_logger(),
        "room_* parameter lengths differ (names=%zu x=%zu y=%zu yaw=%zu); "
        "using the first %zu", names.size(), xs.size(), ys.size(), yaws.size(), n);
    }
    for (size_t i = 0; i < n; ++i) {
      rooms_.push_back({names[i], xs[i], ys[i], yaws[i]});
      visited_.push_back(false);
    }
  }

  void load_targets()
  {
    auto ids = declare_parameter<std::vector<std::string>>(
      "target_ids", {"box_a", "box_b", "box_c"});
    auto labels = declare_parameter<std::vector<std::string>>(
      "target_labels", {"Box A", "Box B", "Box C"});
    auto colors = declare_parameter<std::vector<std::string>>(
      "target_colors", {"red", "blue", "green"});
    auto shapes = declare_parameter<std::vector<std::string>>(
      "target_shapes", {"box", "box", "box"});
    const size_t n = std::min({ids.size(), labels.size(), colors.size(), shapes.size()});
    if (n == 0) {
      RCLCPP_ERROR(get_logger(), "No search targets configured; search disabled");
      return;
    }
    if (ids.size() != labels.size() || ids.size() != colors.size() ||
      ids.size() != shapes.size())
    {
      RCLCPP_WARN(
        get_logger(),
        "target_* parameter lengths differ (ids=%zu labels=%zu colors=%zu shapes=%zu); "
        "using the first %zu", ids.size(), labels.size(), colors.size(), shapes.size(), n);
    }
    for (size_t i = 0; i < n; ++i) {
      Target target;
      target.id = to_lower(ids[i]);
      target.label = labels[i];
      target.color = to_lower(colors[i]);
      target.shape = to_lower(shapes[i]);
      if (target.shape == "any") {
        target.shape.clear();
      }
      targets_.push_back(target);
    }
  }

  bool resolve_target(const std::string & text, Target & target) const
  {
    const std::string key = normalize_key(text);
    for (const auto & candidate : targets_) {
      if (key == normalize_key(candidate.id) ||
        key == normalize_key(candidate.label))
      {
        target = candidate;
        return true;
      }
    }
    return false;
  }

  std::string target_list_string() const
  {
    std::string out;
    for (size_t i = 0; i < targets_.size(); ++i) {
      if (i) {
        out += ", ";
      }
      out += targets_[i].id + " (" + targets_[i].label + " = " +
        targets_[i].color + " " + targets_[i].shape + ")";
    }
    return out;
  }

  std::string target_display() const
  {
    if (target_.label.empty()) {
      return target_.id;
    }
    return target_.label + " (" + target_.color + " " + target_.shape + ")";
  }

  std::string room_list_string() const
  {
    std::string out;
    for (size_t i = 0; i < rooms_.size(); ++i) {
      if (i) {
        out += ", ";
      }
      out += rooms_[i].name;
    }
    return out;
  }

  static std::string state_name(State state)
  {
    switch (state) {
      case State::kIdle: return "idle";
      case State::kNavigating: return "navigating";
      case State::kSpinning: return "spinning";
      case State::kFound: return "found";
      case State::kNotFound: return "not_found";
      case State::kCanceled: return "canceled";
      case State::kError: return "error";
    }
    return "error";
  }

  // ----- command parsing -------------------------------------------------

  bool is_stop_word(const std::string & text) const
  {
    const std::string key = normalize_key(text);
    return key == "stop" || key == "batal" || key == "berhenti" ||
           key == "cancel" || key == "canceled" || key == "cancelled";
  }

  void on_command(const std::string & raw)
  {
    std::string text = trimmed(raw);
    Target target;
    bool stop = false;

    if (!text.empty() && text.front() == '{') {
      try {
        const auto json = nlohmann::json::parse(text);
        if (json.contains("action") && json["action"].is_string()) {
          const std::string action = to_lower(trimmed(json["action"].get<std::string>()));
          if (action == "stop" || action == "cancel") {
            stop = true;
          }
        }
        if (!stop) {
          if (json.contains("target") && json["target"].is_string()) {
            text = trimmed(json["target"].get<std::string>());
          } else if (json.contains("target_id") && json["target_id"].is_string()) {
            text = trimmed(json["target_id"].get<std::string>());
          } else if (json.contains("target") && json["target"].is_object()) {
            const auto & obj = json["target"];
            if (obj.contains("id") && obj["id"].is_string()) {
              text = trimmed(obj["id"].get<std::string>());
            }
          }
        }
      } catch (const std::exception &) {
        // Not JSON after all: treat as plain target id.
      }
    }

    if (!stop && is_stop_word(text)) {
      stop = true;
    }

    if (stop) {
      command_text_ = "stop";
      stop_mission();
      return;
    }

    if (!resolve_target(text, target)) {
      if (state_ == State::kNavigating || state_ == State::kSpinning) {
        stop_mission(false);
      }
      command_text_ = text;
      state_ = State::kError;
      message_ = "Target tidak dikenali. Pilih: " + target_list_string();
      RCLCPP_WARN(get_logger(), "Command '%s' rejected: %s", text.c_str(), message_.c_str());
      publish_status();
      return;
    }

    start_mission(target);
  }

  // ----- missions --------------------------------------------------------

  void start_mission(const Target & target)
  {
    if (state_ == State::kNavigating || state_ == State::kSpinning) {
      stop_mission(false);
    }
    command_text_ = target.id;
    target_ = target;
    found_json_ = nlohmann::json();
    memory_.clear();
    std::fill(visited_.begin(), visited_.end(), false);
    current_room_ = -1;
    message_ = "Mencari " + target_display() + "...";
    RCLCPP_INFO(
      get_logger(), "New search mission: target id=%s label='%s' color=%s shape=%s",
      target_.id.c_str(), target_.label.c_str(), target_.color.c_str(),
      target_.shape.empty() ? "*" : target_.shape.c_str());
    start_next_room();
  }

  void stop_mission(bool announce = true)
  {
    if (state_ == State::kNavigating) {
      ++goal_seq_;
      if (nav_goal_handle_) {
        nav_client_->async_cancel_goal(nav_goal_handle_);
        nav_goal_handle_.reset();
      }
    }
    stop_robot();
    if (announce) {
      state_ = State::kCanceled;
      message_ = "Pencarian dihentikan";
      RCLCPP_INFO(get_logger(), "Search stopped");
      publish_status();
    }
  }

  void start_next_room()
  {
    const size_t n = rooms_.size();
    const size_t start = current_room_ < 0 ? 0 : static_cast<size_t>(current_room_);
    for (size_t step = 0; step < n; ++step) {
      const size_t idx = (start + step) % n;
      if (visited_[idx]) {
        continue;
      }
      begin_room(static_cast<int>(idx));
      return;
    }
    state_ = State::kNotFound;
    current_room_ = -1;
    message_ = target_display() + " tidak ditemukan di " +
      std::to_string(rooms_.size()) + " ruangan";
    stop_robot();
    RCLCPP_INFO(get_logger(), "Search finished: %s", message_.c_str());
    publish_status();
  }

  void begin_room(int index)
  {
    current_room_ = index;
    const Room & room = rooms_[index];
    state_ = State::kNavigating;
    message_ = "Menuju ruangan " + room.name;

    double px = 0.0, py = 0.0, pyaw = 0.0;
    const bool have_pose = lookup_pose(px, py, pyaw);
    if (have_pose) {
      const double dist = std::hypot(px - room.x, py - room.y);
      if (dist <= skip_distance_) {
        RCLCPP_INFO(
          get_logger(), "Already in room '%s' (%.2f m from viewpoint), spinning",
          room.name.c_str(), dist);
        enter_spin();
        return;
      }
    }

    if (!nav_client_->wait_for_action_server(std::chrono::milliseconds(500))) {
      visited_[index] = true;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Nav2 /navigate_to_pose not available yet, skipping room '%s'",
        room.name.c_str());
      state_ = State::kError;
      message_ = "Nav2 /navigate_to_pose tidak tersedia";
      publish_status();
      // Do not silently skip rooms before Nav2 is up: leave this room
      // unvisited and fail the mission cleanly instead.
      visited_[index] = false;
      return;
    }

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = room.x;
    goal.pose.pose.position.y = room.y;
    goal.pose.pose.orientation.z = std::sin(room.yaw * 0.5);
    goal.pose.pose.orientation.w = std::cos(room.yaw * 0.5);

    const int seq = ++goal_seq_;
    nav_started_ = std::chrono::steady_clock::now();
    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback =
      [this, seq](const GoalHandleNavigate::SharedPtr & handle) {
        if (seq != goal_seq_ || state_ != State::kNavigating) {
          return;
        }
        if (!handle) {
          on_nav_failed(seq, "Goal ditolak Nav2");
          return;
        }
        nav_goal_handle_ = handle;
        RCLCPP_INFO(
          get_logger(), "Navigating to room '%s' viewpoint (%.2f, %.2f)",
          rooms_[current_room_].name.c_str(),
          rooms_[current_room_].x, rooms_[current_room_].y);
        publish_status();
      };
    options.result_callback =
      [this, seq](const GoalHandleNavigate::WrappedResult & result) {
        if (seq != goal_seq_ || state_ != State::kNavigating) {
          return;
        }
        nav_goal_handle_.reset();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          enter_spin();
        } else {
          on_nav_failed(seq, "Nav2 gagal mencapai viewpoint");
        }
      };
    nav_client_->async_send_goal(goal, options);
    RCLCPP_INFO(get_logger(), "Goal sent for room '%s'", room.name.c_str());
    publish_status();
  }

  void on_nav_failed(int seq, const std::string & reason)
  {
    if (seq != goal_seq_ || state_ != State::kNavigating) {
      return;
    }
    nav_goal_handle_.reset();
    const std::string room = current_room_ >= 0 ? rooms_[current_room_].name : "?";
    RCLCPP_WARN(get_logger(), "Navigation to room '%s' failed: %s",
      room.c_str(), reason.c_str());
    if (current_room_ >= 0) {
      visited_[current_room_] = true;
    }
    message_ = "Gagal menuju ruangan " + room + ", lanjut ruangan berikutnya";
    publish_status();
    start_next_room();
  }

  void enter_spin()
  {
    state_ = State::kSpinning;
    spin_accumulated_ = 0.0;
    spin_have_yaw_ = false;
    spin_started_ = std::chrono::steady_clock::now();
    message_ = "Memindai ruangan " + rooms_[current_room_].name;
    RCLCPP_INFO(
      get_logger(), "Spinning 360 in room '%s'",
      rooms_[current_room_].name.c_str());
    publish_status();
  }

  void finish_spin()
  {
    stop_robot();
    const int room_index = current_room_;
    const std::string room_name = room_index >= 0 ? rooms_[room_index].name : "?";
    if (room_index >= 0) {
      visited_[room_index] = true;
    }
    RCLCPP_INFO(
      get_logger(), "Scan of room '%s' complete (%.0f deg turned)",
      room_name.c_str(), spin_accumulated_ * 180.0 / kPi);
    start_next_room();
  }

  void stop_robot()
  {
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
  }

  // ----- control loop ----------------------------------------------------

  void on_control_tick()
  {
    if (state_ == State::kNavigating) {
      const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - nav_started_).count();
      if (elapsed > nav_timeout_) {
        RCLCPP_WARN(
          get_logger(), "Navigation timeout (%.0f s) in room '%s'",
          nav_timeout_, current_room_ >= 0 ? rooms_[current_room_].name.c_str() : "?");
        ++goal_seq_;
        if (nav_goal_handle_) {
          nav_client_->async_cancel_goal(nav_goal_handle_);
          nav_goal_handle_.reset();
        }
        if (current_room_ >= 0) {
          visited_[current_room_] = true;
        }
        message_ = "Timeout menuju ruangan, lanjut ruangan berikutnya";
        publish_status();
        start_next_room();
      }
      return;
    }

    if (state_ != State::kSpinning) {
      return;
    }

    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - spin_started_).count();
    double px = 0.0, py = 0.0, pyaw = 0.0;
    if (lookup_pose(px, py, pyaw)) {
      if (!spin_have_yaw_) {
        spin_have_yaw_ = true;
        spin_last_yaw_ = pyaw;
      } else {
        spin_accumulated_ += std::abs(wrap_angle(pyaw - spin_last_yaw_));
        spin_last_yaw_ = pyaw;
      }
    }

    if (spin_accumulated_ >= 2.0 * kPi - 0.02 || elapsed > spin_timeout_) {
      finish_spin();
      return;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = spin_angular_speed_;
    cmd_vel_pub_->publish(cmd);
  }

  // ----- perception ------------------------------------------------------

  void on_detections(const std::string & raw)
  {
    if (state_ != State::kSpinning || current_room_ < 0) {
      return;
    }
    nlohmann::json msg;
    try {
      msg = nlohmann::json::parse(raw);
    } catch (const std::exception &) {
      return;
    }
    if (!msg.contains("detections") || !msg["detections"].is_array()) {
      return;
    }

    double px = 0.0, py = 0.0, pyaw = 0.0;
    lookup_pose(px, py, pyaw);
    const std::string & room = rooms_[current_room_].name;
    const double stamp = msg.value("stamp", 0.0);

    for (const auto & det : msg["detections"]) {
      const std::string color = det.value("color", "");
      const std::string shape = det.value("shape", "unknown");
      const double confidence = det.value("confidence", 0.0);
      if (color.empty()) {
        continue;
      }

      const std::string key = room + "|" + color + "|" + shape;
      auto & entry = memory_[key];
      if (entry.count == 0) {
        entry.room = room;
        entry.color = color;
        entry.shape = shape;
      }
      entry.count += 1;
      entry.last_seen = stamp;
      if (confidence > entry.confidence) {
        entry.confidence = confidence;
        entry.bearing_deg = det.value("bearing_deg", 0.0);
        entry.pose_x = px;
        entry.pose_y = py;
        entry.pose_yaw = pyaw;
      }

      if (state_ != State::kSpinning) {
        continue;  // a previous detection already matched this frame
      }
      const bool color_ok = color == target_.color;
      const bool shape_ok = target_.shape.empty() || shape == target_.shape;
      if (color_ok && shape_ok && confidence >= min_confidence_) {
        found_json_ = {
          {"target", target_.id},
          {"label", target_.label},
          {"room", room},
          {"color", color},
          {"shape", shape},
          {"confidence", confidence},
          {"bearing_deg", det.value("bearing_deg", 0.0)},
          {"robot_x", px},
          {"robot_y", py},
          {"robot_yaw", pyaw},
          {"stamp", stamp},
        };
        visited_[current_room_] = true;
        state_ = State::kFound;
        stop_robot();
        message_ = "Ditemukan " + target_display() + " di ruangan " + room;
        RCLCPP_INFO(
          get_logger(),
          "FOUND %s in room '%s' (color=%s shape=%s confidence %.2f, bearing %.1f deg, robot %.2f,%.2f)",
          target_.label.c_str(), room.c_str(), color.c_str(), shape.c_str(), confidence,
          det.value("bearing_deg", 0.0), px, py);
        publish_status();
      }
    }
  }

  // ----- helpers ---------------------------------------------------------

  bool lookup_pose(double & x, double & y, double & yaw)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform(
        "map", "base_link", tf2::TimePointZero);
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      yaw = yaw_from_quaternion(
        tf.transform.rotation.x, tf.transform.rotation.y,
        tf.transform.rotation.z, tf.transform.rotation.w);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void publish_status()
  {
    nlohmann::json out;
    out["state"] = state_name(state_);
    out["message"] = message_;
    out["command"] = command_text_;
    out["target"] = {
      {"id", target_.id},
      {"label", target_.label},
      {"color", target_.color},
      {"shape", target_.shape},
    };
    out["targets"] = nlohmann::json::array();
    for (const auto & entry : targets_) {
      out["targets"].push_back({
        {"id", entry.id},
        {"label", entry.label},
        {"color", entry.color},
        {"shape", entry.shape},
      });
    }
    out["current_room"] =
      (current_room_ >= 0 && static_cast<size_t>(current_room_) < rooms_.size())
      ? rooms_[current_room_].name : "";
    out["rooms"] = nlohmann::json::array();
    for (size_t i = 0; i < rooms_.size(); ++i) {
      out["rooms"].push_back({
        {"name", rooms_[i].name},
        {"visited", visited_[i]},
        {"current", static_cast<int>(i) == current_room_ &&
          (state_ == State::kNavigating || state_ == State::kSpinning)},
      });
    }
    out["found"] = found_json_.is_null() ? nlohmann::json(nullptr) : found_json_;
    out["memory"] = nlohmann::json::array();
    for (const auto & [key, entry] : memory_) {
      (void)key;
      out["memory"].push_back({
        {"room", entry.room},
        {"color", entry.color},
        {"shape", entry.shape},
        {"confidence", entry.confidence},
        {"bearing_deg", entry.bearing_deg},
        {"robot_x", entry.pose_x},
        {"robot_y", entry.pose_y},
        {"robot_yaw", entry.pose_yaw},
        {"count", entry.count},
        {"last_seen", entry.last_seen},
      });
    }
    double px = 0.0, py = 0.0, pyaw = 0.0;
    const bool have_pose = lookup_pose(px, py, pyaw);
    out["robot"] = {
      {"x", px}, {"y", py}, {"yaw", pyaw}, {"valid", have_pose},
    };
    out["stamp"] = now().seconds();

    std_msgs::msg::String msg;
    msg.data = out.dump();
    status_pub_->publish(msg);
  }

  // Configuration / state
  std::vector<Room> rooms_;
  std::vector<Target> targets_;
  std::vector<bool> visited_;
  int current_room_ = -1;
  std::string command_text_;
  Target target_;
  State state_ = State::kIdle;
  std::string message_ = "Siap. Pilih target: Box A, Box B, Box C";
  nlohmann::json found_json_;
  std::map<std::string, MemoryEntry> memory_;

  double spin_angular_speed_ = 0.8;
  double skip_distance_ = 0.25;
  double spin_timeout_ = 15.0;
  double nav_timeout_ = 60.0;
  double min_confidence_ = 0.50;

  // Goal tracking
  int goal_seq_ = 0;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNavigate::SharedPtr nav_goal_handle_;
  std::chrono::steady_clock::time_point nav_started_{};

  // Spin tracking
  std::chrono::steady_clock::time_point spin_started_{};
  double spin_accumulated_ = 0.0;
  double spin_last_yaw_ = 0.0;
  bool spin_have_yaw_ = false;

  // ROS interfaces
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr detections_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SearchNode>());
  rclcpp::shutdown();
  return 0;
}
