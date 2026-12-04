#!/usr/bin/env bash
# on the Pi: source scripts/env.sh
# already exported values win, e.g. ROS_DOMAIN_ID=5 source scripts/env.sh

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}"
export ROBOT_NAMESPACE="${ROBOT_NAMESPACE:-/robot_4}"
# has to match the RMW set on the create3
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$repo_dir/ros/install/setup.bash" ]; then
  source "$repo_dir/ros/install/setup.bash"
fi
# for `import dfa` in launch files. no venv: ros2 uses the system python and its numpy 1.26
export PYTHONPATH="$repo_dir:$PYTHONPATH"
unset repo_dir
