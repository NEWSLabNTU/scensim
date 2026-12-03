#!/bin/bash
# build.sh <ssv2 install prefix> <ctl|traj|traj_vehicle>: one of SSv2's traffic_simulator harnesses (issue 225),
# against that install's headers and libtraffic_simulator. Run the result with the install's
# setup.bash sourced; put another build's library first on LD_LIBRARY_PATH to run against it.
#   ctl:  stdin lines "remaining_time remaining_distance speed accel with_braking" ->
#         FollowWaypointController::getAcceleration, one line each
#   traj: traj <lanelet2_map.osm> <steps> -> town01_pedestrian's walker, "x y z yaw" per step
#   traj_vehicle: traj_vehicle <lanelet2_map.osm> <steps> <status_time> <target> -> issue 51's
#         parked car, "x y z yaw speed" per step
set -euo pipefail
I=${1:?usage: build.sh <ssv2 install prefix> <ctl|traj|traj_vehicle>}
name=${2:?usage: build.sh <ssv2 install prefix> <ctl|traj|traj_vehicle>}
here=$(cd "$(dirname "$0")" && pwd)
R=/opt/ros/${ROS_DISTRO:-humble}/include
args=()
for d in "$I"/*/include; do args+=("-I$d"); for s in "$d"/*/; do args+=("-I$s"); done; done
for p in geometry_msgs std_msgs builtin_interfaces rosidl_runtime_cpp rosidl_runtime_c \
  rosidl_typesupport_interface rcutils rclcpp rcl rmw rcl_interfaces rcpputils libstatistics_collector \
  statistics_msgs rcl_yaml_param_parser tracetools lanelet2_core lanelet2_io lanelet2_routing \
  lanelet2_traffic_rules lanelet2_projection lanelet2_matching autoware_lanelet2_extension \
  visualization_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs tf2_msgs autoware_map_msgs \
  autoware_perception_msgs autoware_planning_msgs autoware_vehicle_msgs autoware_control_msgs \
  autoware_internal_debug_msgs unique_identifier_msgs nav_msgs rosgraph_msgs magic_enum tl_expected \
  message_filters ament_index_cpp class_loader pluginlib rclcpp_components composition_interfaces \
  rosbag2_cpp; do args+=("-I$R/$p"); done
libs=()
for d in "$I"/*/lib; do libs+=("-L$d" "-Wl,-rpath,$d"); done
g++ -std=c++17 -O2 "$here/$name.cpp" -o "$name" "${args[@]}" -I"$R" -I/usr/include/eigen3 \
  -ltraffic_simulator "${libs[@]}" -L/opt/ros/${ROS_DISTRO:-humble}/lib
