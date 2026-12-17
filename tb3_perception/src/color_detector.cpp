/// Lightweight colour + shape detector for the Waffle Pi camera.
///
/// Subscribes to ``/camera/image_raw``, thresholds each known object colour
/// in HSV, filters blobs by area/fill and publishes JSON detections on
/// ``/perception/detections``. An annotated BGR stream on
/// ``/perception/annotated`` can be viewed with web_video_server.
///
/// Object shapes in tb3_world are deliberately distinguishable by silhouette
/// aspect ratio: boxes are wide and low (0.5 x 0.5 x 0.35 m) while cylinders
/// are narrow and tall (0.34 m diameter x 0.65 m tall). Shape is therefore the
/// bounding-box aspect ratio, and ``unknown`` when neither ratio is clear.
///
/// Detection JSON:
///   {"stamp": 1.234, "width": 640, "height": 480, "detections": [
///     {"color": "red", "shape": "box", "confidence": 0.87,
///      "bearing_deg": -4.2, "center_x": 312, "center_y": 240,
///      "width": 96, "height": 68, "area": 5400}]}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
struct ColorSpec
{
  const char * name;
  cv::Scalar hsv_lo_1;  // OpenCV H in [0, 179], S/V in [0, 255]
  cv::Scalar hsv_hi_1;
  bool wrap_hue;        // red wraps around hue 0/179
  cv::Scalar hsv_lo_2;
  cv::Scalar hsv_hi_2;
  cv::Scalar bgr;
};

// Saturation/value floors are low enough for shaded faces in Gazebo while
// still rejecting the grey walls and floor (which have low saturation).
const std::vector<ColorSpec> kColors = {
  {"red",    {0, 110, 55},   {8, 255, 255},   true,  {172, 110, 55}, {179, 255, 255}, {40, 30, 200}},
  {"orange", {9, 120, 70},   {21, 255, 255},  false, {0, 0, 0},      {0, 0, 0},      {0, 120, 240}},
  {"yellow", {22, 110, 70},  {36, 255, 255},  false, {0, 0, 0},      {0, 0, 0},      {30, 210, 235}},
  {"green",  {40, 80, 45},   {88, 255, 255},  false, {0, 0, 0},      {0, 0, 0},      {50, 190, 50}},
  {"blue",   {95, 90, 50},   {130, 255, 255}, false, {0, 0, 0},      {0, 0, 0},      {220, 90, 30}},
};

struct Detection
{
  std::string color;
  std::string shape;
  double confidence = 0.0;
  double bearing_deg = 0.0;
  int center_x = 0;
  int center_y = 0;
  int width = 0;
  int height = 0;
  double area = 0.0;
  cv::Scalar draw_bgr;
};

class ColorDetector : public rclcpp::Node
{
public:
  ColorDetector()
  : Node("tb3_perception")
  {
    min_area_ = declare_parameter<double>("min_area", 220.0);
    min_fill_ = declare_parameter<double>("min_fill", 0.42);
    min_width_ = declare_parameter<double>("min_width", 60.0);
    min_height_ = declare_parameter<double>("min_height", 55.0);
    border_margin_ = declare_parameter<int>("border_margin", 2);
    min_interval_ = declare_parameter<double>("min_interval", 0.10);
    hfov_ = declare_parameter<double>("hfov", 1.085595);
    box_aspect_ = declare_parameter<double>("box_aspect", 1.12);
    cylinder_aspect_ = declare_parameter<double>("cylinder_aspect", 1.25);
    cylinder_max_aspect_ = declare_parameter<double>("cylinder_max_aspect", 2.8);
    jpeg_quality_ = declare_parameter<int>("jpeg_quality", 80);
    publish_annotated_ = declare_parameter<bool>("publish_annotated", true);

    detections_pub_ = create_publisher<std_msgs::msg::String>(
      "/perception/detections", 10);
    annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/perception/annotated", 2);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {on_image(msg);});

    RCLCPP_INFO(
      get_logger(),
      "tb3_perception ready: /camera/image_raw -> /perception/detections "
      "(min_area %.0f px, min_size %.0fx%.0f px, hfov %.3f rad)",
      min_area_, min_width_, min_height_, hfov_);
  }

private:
  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    const auto now = std::chrono::steady_clock::now();
    if (last_process_.time_since_epoch().count() != 0 &&
      now - last_process_ < std::chrono::duration<double>(min_interval_))
    {
      return;
    }
    last_process_ = now;

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & exc) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot convert camera image: %s", exc.what());
      return;
    }

    const cv::Mat & bgr = cv_ptr->image;
    if (bgr.empty()) {
      return;
    }
    const int width = bgr.cols;
    const double fx = (width * 0.5) / std::tan(hfov_ * 0.5);

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    std::vector<Detection> detections;
    for (const auto & spec : kColors) {
      cv::Mat mask;
      cv::inRange(hsv, spec.hsv_lo_1, spec.hsv_hi_1, mask);
      if (spec.wrap_hue) {
        cv::Mat mask2;
        cv::inRange(hsv, spec.hsv_lo_2, spec.hsv_hi_2, mask2);
        cv::bitwise_or(mask, mask2, mask);
      }

      const cv::Mat kernel_open = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
      const cv::Mat kernel_close = cv::getStructuringElement(cv::MORPH_RECT, {5, 5});
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_open);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_close);

      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto & contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < min_area_) {
          continue;
        }
        const cv::Rect rect = cv::boundingRect(contour);
        if (rect.height <= 0 || rect.width <= 0) {
          continue;
        }
        // Partial silhouettes: a blob clipped by the image border (object
        // leaving the frame while spinning) or a sliver peeking through a
        // doorway has a distorted aspect ratio and is not a valid shape.
        if (rect.x <= border_margin_ || rect.y <= border_margin_ ||
          rect.x + rect.width >= bgr.cols - border_margin_ ||
          rect.y + rect.height >= bgr.rows - border_margin_)
        {
          continue;
        }
        if (rect.width < min_width_ || rect.height < min_height_) {
          continue;
        }
        const double fill = area / static_cast<double>(rect.width * rect.height);
        if (fill < min_fill_) {
          continue;
        }

        Detection det;
        det.color = spec.name;
        det.draw_bgr = spec.bgr;
        const double aspect = static_cast<double>(rect.width) /
          static_cast<double>(rect.height);
        if (aspect >= box_aspect_) {
          det.shape = "box";
        } else if (1.0 / aspect >= cylinder_aspect_ &&
          1.0 / aspect <= cylinder_max_aspect_)
        {
          det.shape = "cylinder";
        } else {
          det.shape = "unknown";
        }
        // Blob confidence: compact blobs with enough pixels score higher.
        const double fill_score = std::clamp((fill - min_fill_) / 0.35, 0.0, 1.0);
        const double area_score = std::clamp(area / 3000.0, 0.0, 1.0);
        det.confidence = std::clamp(0.45 + 0.35 * fill_score + 0.20 * area_score, 0.0, 1.0);
        det.center_x = rect.x + rect.width / 2;
        det.center_y = rect.y + rect.height / 2;
        det.width = rect.width;
        det.height = rect.height;
        det.area = area;
        // Positive bearing = object to the right of the camera optical axis.
        det.bearing_deg = std::atan2(
          static_cast<double>(det.center_x) - width * 0.5, fx) * 180.0 / M_PI;
        detections.push_back(det);
      }
    }

    publish_detections(msg, detections);
    if (publish_annotated_) {
      publish_annotated(msg, bgr, detections);
    }
  }

  void publish_detections(
    const sensor_msgs::msg::Image::SharedPtr & msg,
    const std::vector<Detection> & detections)
  {
    nlohmann::json out;
    out["stamp"] = static_cast<double>(msg->header.stamp.sec) +
      static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    out["width"] = msg->width;
    out["height"] = msg->height;
    out["detections"] = nlohmann::json::array();
    for (const auto & det : detections) {
      out["detections"].push_back({
        {"color", det.color},
        {"shape", det.shape},
        {"confidence", det.confidence},
        {"bearing_deg", det.bearing_deg},
        {"center_x", det.center_x},
        {"center_y", det.center_y},
        {"width", det.width},
        {"height", det.height},
        {"area", det.area},
      });
    }
    std_msgs::msg::String out_msg;
    out_msg.data = out.dump();
    detections_pub_->publish(out_msg);
  }

  void publish_annotated(
    const sensor_msgs::msg::Image::SharedPtr & msg,
    const cv::Mat & bgr,
    const std::vector<Detection> & detections)
  {
    cv::Mat canvas = bgr.clone();
    for (const auto & det : detections) {
      const int x = det.center_x - det.width / 2;
      const int y = det.center_y - det.height / 2;
      cv::rectangle(canvas, {x, y, det.width, det.height}, det.draw_bgr, 2);
      const std::string label = det.color + " " + det.shape + " " +
        std::to_string(det.bearing_deg).substr(0, 5) + "deg";
      int baseline = 0;
      const cv::Size text_size = cv::getTextSize(
        label, cv::FONT_HERSHEY_SIMPLEX, 0.45, 1, &baseline);
      const int text_y = std::max(text_size.height + 4, y);
      cv::rectangle(
        canvas, {x, text_y - text_size.height - 4},
        {x + text_size.width + 6, text_y + 2}, det.draw_bgr, cv::FILLED);
      cv::putText(
        canvas, label, {x + 3, text_y},
        cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 255, 255}, 1, cv::LINE_AA);
    }
    cv_bridge::CvImage out;
    out.header = msg->header;
    out.encoding = "bgr8";
    out.image = canvas;
    auto ros_msg = out.toImageMsg();
    ros_msg->header = msg->header;
    annotated_pub_->publish(*ros_msg);
  }

  double min_area_ = 220.0;
  double min_fill_ = 0.42;
  double min_width_ = 60.0;
  double min_height_ = 55.0;
  int border_margin_ = 2;
  double min_interval_ = 0.10;
  double hfov_ = 1.085595;
  double box_aspect_ = 1.12;
  double cylinder_aspect_ = 1.25;
  double cylinder_max_aspect_ = 2.8;
  int jpeg_quality_ = 80;
  bool publish_annotated_ = true;

  std::chrono::steady_clock::time_point last_process_{};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColorDetector>());
  rclcpp::shutdown();
  return 0;
}
