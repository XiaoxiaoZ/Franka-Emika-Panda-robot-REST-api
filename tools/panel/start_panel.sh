#!/bin/bash
# Start the FrankaServer control panel. Run with sudo: the robot stack runs as root.
#   sudo tools/panel/start_panel.sh            -> http://<this host>:5050
# Extra settings go in front, e.g.  sudo FRANKA_PANEL_MODE=sim tools/panel/start_panel.sh
HERE="$(cd "$(dirname "$0")" && pwd)"
USER_HOME=$(getent passwd "${SUDO_USER:-$USER}" | cut -d: -f6)
source /opt/ros/noetic/setup.bash
[ -f "$USER_HOME/catkin_ws/devel/setup.bash" ] && source "$USER_HOME/catkin_ws/devel/setup.bash"
export FRANKA_CATKIN_WS="${FRANKA_CATKIN_WS:-$USER_HOME/catkin_ws}"
# the panel keeps running in this terminal; Ctrl-C stops the panel only (not the robot)
exec python3 "$HERE/panel.py"
