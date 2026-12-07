# Source this for anything that must talk to a SIMULATION master only.
# SIM_ID selects one of several independent sims (default 0):
#   ROS master 11312+SIM_ID, dev API server 127.0.0.1:5100+SIM_ID, files under /tmp/franka_sim[SIM_ID].
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
export SIM_ID="${SIM_ID:-0}"
if [ "$SIM_ID" = "0" ]; then _sfx=""; else _sfx="$SIM_ID"; fi
export SIM_DIR="${SIM_DIR:-/tmp/franka_sim$_sfx}"
export SIM_MASTER_PORT=$((11312 + SIM_ID))
export SIM_API_PORT=$((5100 + SIM_ID))
export ROS_MASTER_URI=http://127.0.0.1:$SIM_MASTER_PORT
export ROS_HOSTNAME=127.0.0.1
export ROS_LOG_DIR="$SIM_DIR/roslog"
mkdir -p "$SIM_DIR"
