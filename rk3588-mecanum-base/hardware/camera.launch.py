from pathlib import Path
import json
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


ROOT = Path(__file__).resolve().parent


def start_camera(context):
    mode = LaunchConfiguration("camera_mode").perform(context)
    if mode == "off":
        return []
    if mode == "astra":
        return [IncludeLaunchDescription(AnyLaunchDescriptionSource(str(ROOT / "astra_pro.launch.xml")))]

    command = [sys.executable, "-B", str(ROOT / "usb_camera.py"), "--ros-args"]
    device = LaunchConfiguration("video_device").perform(context)
    if device:
        command += ["-p", f"video_device:={json.dumps(device)}"]
    for name in ("width", "height", "fps"):
        value = int(LaunchConfiguration("usb_" + name).perform(context))
        if value <= 0:
            raise ValueError(f"usb_{name} 必须大于 0")
        command += ["-p", f"{name}:={value}"]
    return [ExecuteProcess(cmd=command, name="ikun_usb_camera", output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera_mode", default_value="off", choices=["off", "usb", "astra"],
                              description="关闭相机、普通 USB 彩色相机或 Astra Pro RGB-D"),
        DeclareLaunchArgument("video_device", default_value="",
                              description="USB 彩色相机的 V4L2 设备名"),
        DeclareLaunchArgument("usb_width", default_value="640"),
        DeclareLaunchArgument("usb_height", default_value="480"),
        DeclareLaunchArgument("usb_fps", default_value="15"),
        OpaqueFunction(function=start_camera),
    ])
