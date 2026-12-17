SHELL := /bin/bash

ROS_DISTRO ?= lyrical
ROS_SETUP ?= /opt/ros/$(ROS_DISTRO)/setup.bash
WS ?= $(abspath $(CURDIR)/../..)
PACKAGES ?= tb3_sim tb3_slam tb3_nav tb3_perception tb3_search tb3_web
BUILD_FLAGS ?= --symlink-install
MAP_NAME ?= $(CURDIR)/tb3_slam/maps/tb3_world
TEXT ?= cari kotak merah
ARGS ?=
GOAL_X ?= 0.0
GOAL_Y ?= 3.5
GOAL_YAW ?= 0.0

ROS_ENV = . "$(ROS_SETUP)" && if [ -f "$(WS)/install/setup.bash" ]; then . "$(WS)/install/setup.bash"; fi

.PHONY: help build build-all sim sim-headless slam slam-headless nav nav-headless search web web-bridge web-build find goal map reset topics gpu test clean

help:
	@printf 'Usage: make <target>\n\n'
	@printf 'Targets:\n'
	@printf '  build          Build tb3_sim + tb3_slam + tb3_nav + tb3_perception + tb3_search + tb3_web\n'
	@printf '  build-all      Build every package in the colcon workspace\n'
	@printf '  sim            Launch Gazebo + RViz simulation\n'
	@printf '  sim-headless   Launch Gazebo without GUI/RViz (camera off, lightest)\n'
	@printf '  slam           Launch simulation + slam_toolbox + RViz\n'
	@printf '  slam-headless  Launch simulation + slam_toolbox without GUI/RViz\n'
	@printf '  nav            Launch simulation + Nav2 (AMCL on saved map) + RViz\n'
	@printf '  nav-headless   Launch simulation + Nav2 without GUI/RViz\n'
	@printf '  search         Launch sim + Nav2 + perception + search mission manager\n'
	@printf '  web            Launch full headless search stack + web dashboard (tb3_web)\n'
	@printf '  web-bridge     Launch only rosbridge + web_video_server + dashboard\n'
	@printf '  web-build      Rebuild web/dist with npm (only after editing web/)\n'
	@printf '  find           Send a natural-language request to /search_command (TEXT=...)\n'
	@printf '  goal           Send NavigateToPose goal to GOAL_X, GOAL_Y, GOAL_YAW\n'
	@printf '  map            Save the live /map to tb3_slam/maps/tb3_world\n'
	@printf '  reset          Call /reset_robot (same as pressing r in Gazebo)\n'
	@printf '  topics         List ROS 2 topics\n'
	@printf '  gpu            Show the OpenGL renderer with and without Mesa d3d12 (WSL2)\n'
	@printf '  test           Run colcon tests for the custom packages\n'
	@printf '  clean          Remove build/install dirs for %s\n' '$(PACKAGES)'
	@printf '\nVariables:\n'
	@printf '  ROS_DISTRO=%s  WS=%s\n' '$(ROS_DISTRO)' '$(WS)'
	@printf '  PACKAGES=%s\n' '$(PACKAGES)'
	@printf '  MAP_NAME=%s\n' '$(MAP_NAME)'
	@printf '  TEXT=%s  (request for make find)\n' '$(TEXT)'
	@printf '  ARGS=%s  (extra launch args, e.g. make sim ARGS="camera:=false")\n' '$(ARGS)'
	@printf '  GOAL_X=%s  GOAL_Y=%s  GOAL_YAW=%s  (target for make goal)\n' '$(GOAL_X)' '$(GOAL_Y)' '$(GOAL_YAW)'

build:
	@$(ROS_ENV); cd "$(WS)" && colcon build $(BUILD_FLAGS) --packages-select $(PACKAGES)

build-all:
	@$(ROS_ENV); cd "$(WS)" && colcon build $(BUILD_FLAGS)

sim:
	@$(ROS_ENV); ros2 launch tb3_sim sim.launch.py $(ARGS)

sim-headless:
	@$(ROS_ENV); ros2 launch tb3_sim sim.launch.py gui:=false use_rviz:=false camera:=false $(ARGS)

slam:
	@$(ROS_ENV); ros2 launch tb3_slam slam.launch.py $(ARGS)

slam-headless:
	@$(ROS_ENV); ros2 launch tb3_slam slam.launch.py gui:=false rviz:=false $(ARGS)

nav:
	@$(ROS_ENV); ros2 launch tb3_nav nav.launch.py $(ARGS)

nav-headless:
	@$(ROS_ENV); ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false $(ARGS)

search:
	@$(ROS_ENV); ros2 launch tb3_search search.launch.py $(ARGS)

web:
	@$(ROS_ENV); ros2 launch tb3_web web_nav.launch.py $(ARGS)

web-bridge:
	@$(ROS_ENV); ros2 launch tb3_web web.launch.py $(ARGS)

web-build:
	@cd "$(CURDIR)/web" && npm install --no-audit --no-fund && npm run build

find:
	@$(ROS_ENV); ros2 run tb3_search search_cli $(TEXT)

goal:
	@$(ROS_ENV); ros2 run tb3_nav send_goal $(GOAL_X) $(GOAL_Y) $(GOAL_YAW)

map:
	@mkdir -p "$(dir $(MAP_NAME))"
	@$(ROS_ENV); ros2 run nav2_map_server map_saver_cli -f "$(MAP_NAME)" -t /map

reset:
	@$(ROS_ENV); ros2 service call /reset_robot std_srvs/srv/Trigger "{}"

topics:
	@$(ROS_ENV); ros2 topic list

gpu:
	@command -v glxinfo >/dev/null || { echo 'glxinfo not found: sudo apt install mesa-utils'; exit 1; }
	@printf 'software (llvmpipe): '; glxinfo -B 2>/dev/null | sed -n 's/.*OpenGL renderer string: //p' | head -1
	@printf 'mesa d3d12         : '; MESA_LOADER_DRIVER_OVERRIDE=d3d12 GALLIUM_DRIVER=d3d12 glxinfo -B 2>/dev/null | sed -n 's/.*OpenGL renderer string: //p' | head -1

test:
	@$(ROS_ENV); cd "$(WS)" && colcon test --packages-select $(PACKAGES) && colcon test-result --verbose

clean:
	@for pkg in $(PACKAGES); do \
		rm -rf "$(WS)/build/$$pkg" "$(WS)/install/$$pkg"; \
	done
	@printf 'Removed build/install dirs for: %s\n' '$(PACKAGES)'
