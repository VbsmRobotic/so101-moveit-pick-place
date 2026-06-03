#!/usr/bin/env bash
# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>
# Stop ALL MoveIt / ROS2 demo processes. Run before every launch.
set -euo pipefail
echo "Stopping MoveIt demo processes..."

pkill -9 -f "ros2 launch so101" 2>/dev/null || true
pkill -9 -f "so101_moveit_config/demo.launch" 2>/dev/null || true
pkill -9 -f "so101_pick_place" 2>/dev/null || true
pkill -9 -f "pick_and_place" 2>/dev/null || true
pkill -9 -f "moveit_ros_move_group/move_group" 2>/dev/null || true
pkill -9 -f "controller_manager/ros2_control_node" 2>/dev/null || true
pkill -9 -f "controller_manager/spawner" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "static_transform_publisher" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
sleep 3

REMAIN=$(pgrep -af "moveit_ros_move_group|ros2_control_node|/robot_state_publisher|static_transform_publisher|/rviz2|controller_manager/spawner" 2>/dev/null | wc -l)
if [ "${REMAIN}" -gt 0 ]; then
  echo "Warning: ${REMAIN} related process(es) may still be running:"
  pgrep -af "moveit_ros_move_group|ros2_control_node|/robot_state_publisher|static_transform_publisher|/rviz2|controller_manager/spawner" 2>/dev/null || true
  echo "Try: kill -9 <pid>  or reboot the machine if ROS stays broken."
else
  echo "OK — all stopped. Launch demo again (one terminal only)."
fi
