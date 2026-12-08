#!/bin/bash
# Gazebo 11 (physics, headless) + franka_gazebo Panda with the Franka hand +
# MoveIt move_group wired to the Gazebo effort_joint_trajectory_controller,
# on its own ROS master (11320) and gzserver port (11365) -- never the robot's.
# Uses the stock panda_moveit_config/demo_gazebo.launch (nothing under /opt/ros
# is changed); the robot model comes from ~/catkin_ws franka_description
# (locally patched: 20 mm hand adapter + custom finger collision boxes).
# Extra roslaunch args are passed through (e.g. world:=...).
HERE="$(cd "$(dirname "$0")" && pwd)"; source "$HERE/env.sh"
setsid nohup roslaunch -p "$SIM_MASTER_PORT" panda_moveit_config demo_gazebo.launch \
    gazebo_gui:=false use_rviz:=false "$@" > "$SIM_DIR/gazebo.log" 2>&1 < /dev/null &
echo $! > "$SIM_DIR/roslaunch.pid"
echo "physics sim starting (master :$SIM_MASTER_PORT, gzserver :11365); log $SIM_DIR/gazebo.log"
