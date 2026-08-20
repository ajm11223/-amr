#!/usr/bin/env python3
"""Gamepad teleop for the mecanum base."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


class JoyTeleop(Node):
    def __init__(self):
        super().__init__("joy_teleop")

        self.declare_parameter("max_linear_vel", 0.3)
        self.declare_parameter("max_angular_vel", 1.0)
        self.declare_parameter("enable_axis_control", True)
        self.declare_parameter("axis_linear_x", 1)
        self.declare_parameter("axis_linear_y", 0)
        self.declare_parameter("axis_angular_z", 3)
        self.declare_parameter("scale_linear_x", 1.0)
        self.declare_parameter("scale_linear_y", 1.0)
        self.declare_parameter("scale_angular_z", 1.0)
        self.declare_parameter("axis_deadzone", 0.08)
        self.declare_parameter("enable_button_control", True)
        self.declare_parameter("button_forward", 3)
        self.declare_parameter("button_backward", 0)
        self.declare_parameter("button_left", 2)
        self.declare_parameter("button_right", 1)
        self.declare_parameter("button_rotate_ccw", 4)
        self.declare_parameter("button_rotate_cw", 5)
        self.declare_parameter("enable_button", -1)
        self.declare_parameter("joy_timeout_s", 0.5)

        self._max_v = float(self.get_parameter("max_linear_vel").value)
        self._max_w = float(self.get_parameter("max_angular_vel").value)
        self._axis_enabled = bool(self.get_parameter("enable_axis_control").value)
        self._axis_x = int(self.get_parameter("axis_linear_x").value)
        self._axis_y = int(self.get_parameter("axis_linear_y").value)
        self._axis_w = int(self.get_parameter("axis_angular_z").value)
        self._scale_x = float(self.get_parameter("scale_linear_x").value)
        self._scale_y = float(self.get_parameter("scale_linear_y").value)
        self._scale_w = float(self.get_parameter("scale_angular_z").value)
        self._axis_deadzone = float(self.get_parameter("axis_deadzone").value)
        self._buttons_enabled = bool(self.get_parameter("enable_button_control").value)
        self._btn_fwd = int(self.get_parameter("button_forward").value)
        self._btn_bwd = int(self.get_parameter("button_backward").value)
        self._btn_left = int(self.get_parameter("button_left").value)
        self._btn_right = int(self.get_parameter("button_right").value)
        self._btn_ccw = int(self.get_parameter("button_rotate_ccw").value)
        self._btn_cw = int(self.get_parameter("button_rotate_cw").value)
        self._enable_button = int(self.get_parameter("enable_button").value)
        self._joy_timeout_s = float(self.get_parameter("joy_timeout_s").value)

        self._cmd = Twist()
        self._last_joy_time = None

        self._pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Joy, "joy", self._joy_cb, 10)
        self.create_timer(0.05, self._publish)

        self.get_logger().info(
            "Joy teleop started: left stick x/y strafe/forward, right stick x rotate, "
            "buttons still enabled "
            f"(linear {self._max_v} m/s, angular {self._max_w} rad/s)"
        )

    @staticmethod
    def _pressed(msg: Joy, index: int) -> bool:
        return 0 <= index < len(msg.buttons) and msg.buttons[index] == 1

    def _enabled(self, msg: Joy) -> bool:
        return self._enable_button < 0 or self._pressed(msg, self._enable_button)

    def _axis(self, msg: Joy, index: int) -> float:
        if index < 0 or index >= len(msg.axes):
            return 0.0
        value = float(msg.axes[index])
        return 0.0 if abs(value) < self._axis_deadzone else value

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def _joy_cb(self, msg: Joy):
        cmd = Twist()
        if self._enabled(msg):
            if self._axis_enabled:
                cmd.linear.x += self._max_v * self._scale_x * self._axis(msg, self._axis_x)
                cmd.linear.y += self._max_v * self._scale_y * self._axis(msg, self._axis_y)
                cmd.angular.z += self._max_w * self._scale_w * self._axis(msg, self._axis_w)

            if self._buttons_enabled:
                cmd.linear.x += self._max_v * (
                    self._pressed(msg, self._btn_fwd) - self._pressed(msg, self._btn_bwd)
                )
                cmd.linear.y += self._max_v * (
                    self._pressed(msg, self._btn_left) - self._pressed(msg, self._btn_right)
                )
                cmd.angular.z += self._max_w * (
                    self._pressed(msg, self._btn_ccw) - self._pressed(msg, self._btn_cw)
                )

        cmd.linear.x = self._clamp(cmd.linear.x, self._max_v)
        cmd.linear.y = self._clamp(cmd.linear.y, self._max_v)
        cmd.angular.z = self._clamp(cmd.angular.z, self._max_w)
        self._cmd = cmd
        self._last_joy_time = self.get_clock().now()

    def _publish(self):
        if self._last_joy_time is None:
            return

        age = (self.get_clock().now() - self._last_joy_time).nanoseconds / 1e9
        if age > self._joy_timeout_s:
            self._cmd = Twist()
        self._pub.publish(self._cmd)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
