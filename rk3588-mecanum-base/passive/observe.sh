#!/usr/bin/env bash
# Only N10P Ethernet, the fixed CAD and RViz. There is no actuator input or output.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source "$HOME/Desktop/lidar_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=2
mkdir -p .run
exec flock -n -E 8 .run/hardware-check.lock /usr/bin/python3 -B passive/observe.py "$@"
