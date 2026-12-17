cmake_minimum_required(VERSION 3.10)
project(tb3_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_executable(color_detector src/color_detector.cpp)
target_include_directories(color_detector PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(color_detector
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  cv_bridge::cv_bridge
  ${OpenCV_LIBS}
)

install(TARGETS
  color_detector
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
