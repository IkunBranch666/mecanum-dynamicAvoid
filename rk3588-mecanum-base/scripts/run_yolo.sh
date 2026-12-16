#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/Desktop/lidar_ws/install/local_setup.bash"
prefix="$(ros2 pkg prefix yoyo)"
share="$(ros2 pkg prefix --share yoyo)"
base="$HOME/Desktop/lidar_ws/src/base"
export LD_LIBRARY_PATH="$prefix/lib/yoyo:$base/librknn_api/aarch64:$base/3rdparty/rga/RK3588/lib/Linux/aarch64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ "$#" != 1 || "$1" != real ]]; then
    echo "Usage: bash scripts/run_yolo.sh real" >&2
    exit 2
fi
exec "$prefix/lib/yoyo/pedestrian_detector_node" --ros-args \
    -p model_path:="$share/weights/YOLOv8sReLU.int.rknn" -p enable_visualization:=true
