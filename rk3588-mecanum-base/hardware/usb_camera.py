#!/usr/bin/env python3
"""Publish a UVC camera on the project's ROS 2 colour image topics."""

from pathlib import Path
import stat
import sys

import cv2
from cv_bridge import CvBridge, CvBridgeError
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image


FRAME_ID = "camera_color_optical_frame"


def select_device(requested):
    if requested:
        return Path(requested)
    cameras = sorted(p for p in Path("/dev/v4l/by-id").glob("*-video-index0") if p.exists())
    if len(cameras) > 1:
        raise RuntimeError("发现多路 USB 摄像头，请用 video_device 指定设备")
    return cameras[0] if cameras else Path("/dev/video0")


def run_camera(node):
    fixed = ParameterDescriptor(read_only=True)
    device = select_device(node.declare_parameter("video_device", "", fixed).value)
    width = node.declare_parameter("width", 640, fixed).value
    height = node.declare_parameter("height", 480, fixed).value
    fps = node.declare_parameter("fps", 15, fixed).value
    if min(width, height, fps) <= 0:
        raise RuntimeError("宽、高和采集帧率必须大于 0")
    if not device.exists() or not stat.S_ISCHR(device.stat().st_mode):
        raise RuntimeError(f"USB 摄像头设备未出现：{device}")

    cv2.setNumThreads(1)
    capture = cv2.VideoCapture(str(device), cv2.CAP_V4L2)
    try:
        if not capture.isOpened():
            raise RuntimeError(f"无法打开 {device}，请检查设备号、权限或占用")
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        actual_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = capture.get(cv2.CAP_PROP_FPS)
        node.get_logger().info(
            f"{device} 设备模式 {actual_width}×{actual_height} @ {actual_fps:g} fps，"
            f"发布上限 {fps} fps"
        )

        image_pub = node.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
        info_pub = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
        bridge = CvBridge()
        failures = 0

        def publish_frame():
            nonlocal failures
            ok, frame = capture.read()
            if not ok or frame is None or frame.size == 0:
                failures += 1
                if failures == 3:
                    raise RuntimeError(f"{device} 连续读不到图像，请检查 USB 连接")
                return
            failures = 0
            if frame.ndim == 2:
                frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            elif frame.shape[2] == 4:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
            image = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            image.header.stamp = node.get_clock().now().to_msg()
            image.header.frame_id = FRAME_ID
            # Keep intrinsics zero until the actual UVC camera is calibrated.
            info = CameraInfo(header=image.header, width=image.width, height=image.height)
            image_pub.publish(image)
            info_pub.publish(info)

        node.create_timer(1.0 / fps, publish_frame)
        rclpy.spin(node)
    finally:
        capture.release()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("ikun_usb_camera")
    try:
        run_camera(node)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError, CvBridgeError, cv2.error) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
