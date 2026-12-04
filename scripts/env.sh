#!/usr/bin/env bash
# Source this on the robot's Pi (Ubuntu 24.04 + ROS 2 Jazzy), don't run it:
#   source scripts/env.sh
# Values that are already exported are kept, e.g. ROS_DOMAIN_ID=44 source scripts/env.sh

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-4}"
export ROBOT_NAMESPACE="${ROBOT_NAMESPACE:-/robot_4}"  # read by robot.launch.py
# every node needs the same RMW as the Create 3, it is set on the robot's web page:
# https://iroboteducation.github.io/create3_docs/setup/xml-config/
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$repo_dir/ros/install/setup.bash" ]; then
  source "$repo_dir/ros/install/setup.bash"
fi
# so launch files and nodes can `import dfa`. ros2 runs with the system python, a venv
# wouldn't be seen, and pip's numpy 2 would clash with the numpy 1.26 ROS Jazzy is built on
case ":$PYTHONPATH:" in
  *":$repo_dir:"*) ;;
  *) export PYTHONPATH="$repo_dir${PYTHONPATH:+:$PYTHONPATH}" ;;
esac
unset repo_dir
