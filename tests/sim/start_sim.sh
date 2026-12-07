#!/bin/bash
# MoveIt demo (fake controllers) on its own ROS master (11312+SIM_ID) -- never the robot's.
HERE="$(cd "$(dirname "$0")" && pwd)"; source "$HERE/env.sh"
setsid nohup roslaunch -p "$SIM_MASTER_PORT" panda_moveit_config demo.launch use_rviz:=false > "$SIM_DIR/demo.log" 2>&1 < /dev/null &
echo "sim $SIM_ID: demo.launch on master :$SIM_MASTER_PORT starting; wait for 'You can start planning now!' in $SIM_DIR/demo.log"
