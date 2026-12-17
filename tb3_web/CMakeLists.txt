cmake_minimum_required(VERSION 3.10)
project(tb3_web)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

set(WEB_DIST "${CMAKE_CURRENT_SOURCE_DIR}/../web/dist")
if(NOT EXISTS "${WEB_DIST}/index.html")
  message(FATAL_ERROR
    "web/dist/index.html is missing. Build the dashboard first:\n"
    "  cd ../web && npm install && npm run build\n"
    "or run: make web-build")
endif()

add_executable(web_server src/web_server.cpp)
target_link_libraries(web_server Threads::Threads)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY
  ${WEB_DIST}/
  DESTINATION share/${PROJECT_NAME}/web
)

install(TARGETS
  web_server
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
