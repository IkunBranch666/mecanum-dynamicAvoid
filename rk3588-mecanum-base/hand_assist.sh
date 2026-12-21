#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source "$HOME/Desktop/lidar_ws/install/local_setup.bash"
export C26_ASSIST_DOMAIN=97 ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .run
exec flock -n -E 8 .run/hardware-check.lock /usr/bin/python3 -B -m direction_permit.hand_assist "$@"
