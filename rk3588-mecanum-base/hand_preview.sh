#!/usr/bin/env bash
# Standalone locked bench only. The existing passive/ scripts stay read-only.
set -eo pipefail
cd "$(dirname "$0")"
# Replaying saved scans needs neither the ROS environment nor the lidar driver.
case "${1:-}" in
    --replay|--replay-stm32) ;;
    *) source /opt/ros/jazzy/setup.bash
       source "$HOME/Desktop/lidar_ws/install/local_setup.bash" ;;
esac
export C26_PREVIEW_DOMAIN=96 ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .run
exec flock -n -E 8 .run/hardware-check.lock /usr/bin/python3 -B -m direction_permit.hand_preview "$@"
