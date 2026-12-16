#!/usr/bin/env python3
"""Connect the RF4/F4C26 UART to ROS 2 on RK3588."""

import math
import sys
import termios
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from rf4_uart import (
    COMMAND_PERIOD,
    DEFAULT_PORT,
    MAX_LINEAR_MM_S,
    MAX_YAW_MRAD_S,
    FeedbackParser,
    read_feedback,
    request_emergency_stop,
    send_stop,
    serial_port,
    velocity_frame,
    write_frame,
)


COMMAND_TIMEOUT = 0.25
FEEDBACK_TIMEOUT = 0.30
MAX_ODOMETRY_INTERVAL = 0.25
STOP_VELOCITY = (0, 0, 0)

# Provisional planar covariances for wheel odometry.
POSE_VARIANCE = (0.04, 0.04, 1000.0, 1000.0, 1000.0, 0.10)
TWIST_VARIANCE = (0.04, 0.09, 1000.0, 1000.0, 1000.0, 0.10)


def diagonal_covariance(diagonal):
    covariance = [0.0] * 36
    covariance[::7] = diagonal
    return covariance


class Rf4UartBridge(Node):
    """Publish measured motion and pass fresh, bounded velocity commands to RF4."""

    def __init__(self):
        super().__init__("rf4_uart_bridge")
        fixed = ParameterDescriptor(read_only=True)
        self._port = self.declare_parameter("port", DEFAULT_PORT, fixed).value
        self._enable_motion = self.declare_parameter("enable_motion", False, fixed).value
        self._odom_frame = self.declare_parameter("odom_frame", "odom", fixed).value
        self._base_frame = self.declare_parameter("base_frame", "base_footprint", fixed).value
        self._imu_frame = self.declare_parameter("imu_frame", "imu_link", fixed).value
        publish_tf = self.declare_parameter("publish_tf", True, fixed).value

        self._parser = FeedbackParser()
        self._latest_feedback = None
        self._feedback_at = None
        self._target = STOP_VELOCITY
        self._command_at = None
        self._moving = False
        self._stop_waiting_for_feedback = False
        self._x, self._y, self._yaw = 0.0, 0.0, 0.0

        self._odom_pub = self.create_publisher(Odometry, "/odom_raw", 10)
        self._imu_pub = self.create_publisher(Imu, "/imu/data_raw", 10)
        self._tf = TransformBroadcaster(self) if publish_tf else None

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.01, self._read_serial, clock=self._steady_clock)
        if self._enable_motion:
            self.create_service(Trigger, "~/emergency_stop", self._emergency_stop)
            self.create_subscription(Twist, "/cmd_vel", self._receive_command, 1)
            self.create_timer(COMMAND_PERIOD, self._send_command, clock=self._steady_clock)

    def run(self):
        with serial_port(self._port, writable=self._enable_motion) as fd:
            self._fd = fd
            mode = "已开启速度下发，等待带失联保护的反馈" if self._enable_motion else "只读"
            self.get_logger().info(f"{self._port} · 115200 8N1 · {mode}")
            try:
                rclpy.spin(self)
            finally:
                if self._moving:
                    send_stop(fd)

    def _read_serial(self):
        frames = read_feedback(self._fd, self._parser, 0)
        if not frames:
            return

        now = time.monotonic()
        interval = 0.0 if self._feedback_at is None else now - self._feedback_at
        feedback = frames[-1]
        # Also clear the cached command when fresh data returns before the next TX tick.
        if interval >= FEEDBACK_TIMEOUT or not feedback.has_serial_watchdog or feedback.serial_inhibited:
            self._command_at = None
        if feedback.estop_latched:
            self._stop_waiting_for_feedback = False
        self._feedback_at = now
        self._latest_feedback = feedback
        stamp = self.get_clock().now().to_msg()
        self._publish_odometry(feedback, stamp, interval)

        if feedback.imu_axes is not None:
            self._publish_imu(feedback.imu_axes, stamp)

    def _emergency_stop(self, _request, response):
        self._command_at = None
        self._stop_waiting_for_feedback = True
        try:
            request_emergency_stop(self._fd)
        except (OSError, RuntimeError) as error:
            response.success = False
            response.message = f"急停未确认，请使用实体急停。{error}"
        else:
            self._moving = False
            response.success = True
            response.message = "STM32 已确认急停锁定"
        return response

    def _can_drive(self, now):
        return (self._latest_feedback is not None
                and self._latest_feedback.has_serial_watchdog
                and not self._latest_feedback.serial_inhibited
                and not self._stop_waiting_for_feedback
                and now - self._feedback_at < FEEDBACK_TIMEOUT)

    def _receive_command(self, msg):
        now = time.monotonic()
        requested = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not self._can_drive(now) or not all(math.isfinite(value) for value in requested):
            self._command_at = None
            return
        limits = (MAX_LINEAR_MM_S, MAX_LINEAR_MM_S, MAX_YAW_MRAD_S)
        self._target = tuple(round(max(-limit, min(limit, value * 1000)))
                             for value, limit in zip(requested, limits))
        self._command_at = now

    def _send_command(self):
        now = time.monotonic()
        if not self._can_drive(now) or (self._command_at is not None
                                        and now - self._command_at >= COMMAND_TIMEOUT):
            self._command_at = None
        target = self._target if self._command_at is not None else STOP_VELOCITY
        if target != STOP_VELOCITY:
            # Mark this before writing in case some bytes are transmitted before an error.
            self._moving = True
            write_frame(self._fd, velocity_frame(*target), timeout=0.02)
        elif self._moving:
            write_frame(self._fd, velocity_frame(*STOP_VELOCITY), timeout=0.02)
            self._moving = False

    def _publish_odometry(self, feedback, stamp, interval):
        vx = feedback.vx_mm_s / 1000
        vy = feedback.vy_mm_s / 1000
        wz = feedback.wz_mrad_s / 1000
        if 0 < interval <= MAX_ODOMETRY_INTERVAL:
            mid_yaw = self._yaw + 0.5 * wz * interval
            self._x += (vx * math.cos(mid_yaw) - vy * math.sin(mid_yaw)) * interval
            self._y += (vx * math.sin(mid_yaw) + vy * math.cos(mid_yaw)) * interval
            self._yaw = math.remainder(self._yaw + wz * interval, math.tau)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = math.sin(self._yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self._yaw / 2)
        odom.pose.covariance = diagonal_covariance(POSE_VARIANCE)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = diagonal_covariance(TWIST_VARIANCE)
        self._odom_pub.publish(odom)

        if self._tf:
            transform = TransformStamped(header=odom.header, child_frame_id=self._base_frame)
            transform.transform.translation.x = self._x
            transform.transform.translation.y = self._y
            transform.transform.rotation = odom.pose.pose.orientation
            self._tf.sendTransform(transform)

    def _publish_imu(self, axes, stamp):
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._imu_frame
        imu.orientation.w = 1.0
        imu.orientation_covariance[0] = -1.0
        ax, ay, az, gx, gy, gz = (value / 1000 for value in axes)
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz
        self._imu_pub.publish(imu)


def main():
    rclpy.init()
    node = Rf4UartBridge()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    except (OSError, RuntimeError, termios.error) as error:
        print(f"RF4 串口退出 · {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
