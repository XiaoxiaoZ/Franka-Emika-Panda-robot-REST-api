# Source this for anything that must talk to the PHYSICS simulation only:
# Gazebo + franka_gazebo + MoveIt on its own ROS master (11320), API on :5120.
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
export SIM_DIR="${SIM_DIR:-/tmp/franka_sim_phys}"
export SIM_MASTER_PORT=11320
export SIM_API_PORT=5120
export GAZEBO_MASTER_URI=http://127.0.0.1:11365      # own gzserver port, never the default 11345
export ROS_MASTER_URI=http://127.0.0.1:$SIM_MASTER_PORT
export ROS_HOSTNAME=127.0.0.1
export ROS_LOG_DIR="$SIM_DIR/roslog"
mkdir -p "$SIM_DIR"
