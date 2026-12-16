from pathlib import Path
import math

from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


CONFIG = Path(__file__).resolve().with_name("laser_extrinsics.yaml")


def static_transform(parent, child, xyz, rpy):
    if len(xyz) != 3 or len(rpy) != 3:
        raise ValueError(f"{child} 需要三个位置分量和三个旋转分量")
    values = tuple(float(value) for value in (*xyz, *rpy))
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{child} 外参需要有限数值")
    arguments = []
    for field, value in zip(("x", "y", "z", "roll", "pitch", "yaw"), values):
        arguments.extend(("--" + field, str(value)))
    arguments.extend(("--frame-id", parent, "--child-frame-id", child))
    return Node(
        package="tf2_ros", executable="static_transform_publisher",
        name=f"{child}_static_tf", arguments=arguments, output="screen",
    )


def generate_launch_description():
    with CONFIG.open(encoding="utf-8") as stream:
        calibration = yaml.safe_load(stream)
    pose = calibration["laser_from_base_link"]
    return LaunchDescription([
        static_transform("base_footprint", "base_link",
                         (0, 0, calibration["base_link_height_m"]), (0, 0, 0)),
        static_transform("base_link", "laser", pose["xyz_m"], pose["rpy_rad"]),
    ])
