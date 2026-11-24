#!/bin/bash
set -e
: "${ROS_MASTER_URI:?Set ROS_MASTER_URI and ROS_IP for Baxter first.}"
baxter_master_uri=$(python3 -c '
import os, socket
from urllib.parse import urlsplit
uri = urlsplit(os.environ["ROS_MASTER_URI"])
print("http://{}:{}".format(socket.gethostbyname(uri.hostname), uri.port or 11311))
')
baxter_package_dir=$(dirname "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")")

source "${BAXTER_ROS1_SETUP:-$HOME/catkin_ws/devel_baxter_sdk/setup.bash}"
export ROS_MASTER_URI=$baxter_master_uri
export ROS_PACKAGE_PATH="$baxter_package_dir:$ROS_PACKAGE_PATH"

baxter_description_params=$(mktemp /tmp/baxter-description-XXXXXX.yaml)
python3 "$baxter_package_dir/scripts/ros1_state_adapter.py" --export-robot-description "$baxter_description_params"

cleanup() {
  trap '' INT TERM
  kill -TERM -- "-$baxter_ros1_pid" ${baxter_bridge_pid:+"-$baxter_bridge_pid"} 2>/dev/null || true
  wait 2>/dev/null || true
  rm -f "$baxter_description_params"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid roslaunch "$baxter_package_dir/launch/baxter_ros1.launch" enable_robot:=false &
baxter_ros1_pid=$!

source "${BAXTER_ROS2_SETUP:-$HOME/colcon_ws/install/setup.bash}"
export ROS_MASTER_URI=$baxter_master_uri
setsid ros2 launch jsk_baxter_startup bridge.launch.xml robot_description_params:="$baxter_description_params" "$@" &
baxter_bridge_pid=$!
wait -n "$baxter_ros1_pid" "$baxter_bridge_pid"
