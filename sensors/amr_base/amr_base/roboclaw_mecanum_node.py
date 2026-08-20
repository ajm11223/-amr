import math
import struct
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:  # pragma: no cover - exercised on the robot, not in syntax tests
    serial = None


@dataclass
class WheelSpeeds:
    front_left: float = 0.0
    front_right: float = 0.0
    rear_left: float = 0.0
    rear_right: float = 0.0


class RoboClaw:
    READ_MAIN_BATTERY_VOLTAGE = 24
    READ_SPEED_M1 = 18
    READ_SPEED_M2 = 19
    SPEED_M1 = 35
    SPEED_M2 = 36

    def __init__(self, port: str, baudrate: int, timeout: float, mock: bool, require_ack: bool, logger):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.mock = mock
        self.require_ack = require_ack
        self.logger = logger
        self._lock = threading.Lock()
        self._serial = None
        self._last_ack_warning = 0.0

        if self.mock:
            self.logger.info(f"RoboClaw mock mode enabled for {self.port}")
            return

        if serial is None:
            raise RuntimeError("python3-serial is not installed. Run: sudo apt install python3-serial")

        self._serial = serial.Serial(port=self.port, baudrate=self.baudrate, timeout=self.timeout)
        self.logger.info(f"Opened RoboClaw serial port {self.port} at {self.baudrate} baud")

    def close(self):
        with self._lock:
            if self._serial is not None and self._serial.is_open:
                self._serial.close()

    def set_motor_speeds(self, address: int, m1_qpps: int, m2_qpps: int):
        if self.mock:
            self.logger.debug(
                f"[mock {self.port}] address={address} M1={m1_qpps} qpps M2={m2_qpps} qpps"
            )
            return

        with self._lock:
            self._write_s32(address, self.SPEED_M1, m1_qpps)
            self._write_s32(address, self.SPEED_M2, m2_qpps)

    def read_main_battery_voltage(self, address: int) -> Optional[float]:
        if self.mock:
            return None

        with self._lock:
            value = self._read_u16(address, self.READ_MAIN_BATTERY_VOLTAGE)
        if value is None:
            return None

        return value / 10.0

    def read_motor_speeds(self, address: int) -> Tuple[Optional[int], Optional[int]]:
        """Return measured M1/M2 encoder speeds in signed QPPS.

        RoboClaw commands 18 and 19 return a 32-bit speed followed by a status
        byte. A failed channel is returned as ``None`` so
        callers can retain the previous measurement instead of injecting a
        physically false zero.
        """
        if self.mock:
            return None, None

        with self._lock:
            return (
                self._read_speed(address, self.READ_SPEED_M1),
                self._read_speed(address, self.READ_SPEED_M2),
            )

    def _read_u16(self, address: int, command: int) -> Optional[int]:
        data = self._read_data(address, command, 2)
        if data is None:
            return None
        return struct.unpack(">H", data)[0]

    def _read_speed(self, address: int, command: int) -> Optional[int]:
        data = self._read_data(address, command, 5)
        if data is None:
            return None

        # The controllers used on this robot encode reverse speed as signed
        # two's-complement (for example 0xffffff06 == -250). Interpreting it as
        # an unsigned magnitude produces the observed ~20 million rad/s spike.
        # Status is retained in the CRC-checked frame but is not needed for sign.
        return struct.unpack(">i", data[:4])[0]

    def _read_data(self, address: int, command: int, data_length: int) -> Optional[bytes]:
        packet = bytes([address & 0xFF, command & 0xFF])
        # Read requests are address+command only. CRC is present in the
        # response, unlike write commands where it is part of the request.
        self._serial.reset_input_buffer()
        self._serial.write(packet)

        response_length = data_length + 2
        response = self._serial.read(response_length)
        if len(response) != response_length:
            self._warn_throttled(
                f"No RoboClaw read response on {self.port} address={address} command={command}."
            )
            return None

        data = response[:data_length]
        received_crc = struct.unpack(">H", response[data_length:])[0]
        expected_crc = self._crc16(packet + data)
        if received_crc != expected_crc:
            self._warn_throttled(
                f"Bad RoboClaw CRC on {self.port} address={address} command={command}: "
                f"received=0x{received_crc:04x} expected=0x{expected_crc:04x}."
            )
            return None

        return data

    def _write_s32(self, address: int, command: int, value: int):
        raw_value = struct.pack(">i", int(value))
        packet = bytes([address & 0xFF, command & 0xFF]) + raw_value
        crc = self._crc16(packet)
        self._serial.write(packet + struct.pack(">H", crc))
        if self.require_ack:
            self._read_ack(address, command)

    def _read_ack(self, address: int, command: int):
        ack = self._serial.read(1)
        if ack == b"\xff":
            return

        now = time.monotonic()
        if now - self._last_ack_warning < 1.0:
            return
        self._last_ack_warning = now
        if not ack:
            self.logger.warning(
                f"No RoboClaw ACK on {self.port} address={address} command={command}. "
                "Check packet serial address, serial mode, and port mapping."
            )
        else:
            self.logger.warning(
                f"Unexpected RoboClaw ACK {ack.hex()} on {self.port} "
                f"address={address} command={command}."
            )

    def _warn_throttled(self, message: str):
        now = time.monotonic()
        if now - self._last_ack_warning < 1.0:
            return
        self._last_ack_warning = now
        self.logger.warning(message)

    @staticmethod
    def _crc16(data: bytes) -> int:
        crc = 0
        for byte in data:
            crc ^= byte << 8
            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ 0x1021) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF
        return crc


class RoboClawMecanumNode(Node):
    def __init__(self):
        super().__init__("roboclaw_mecanum_node")

        self.declare_parameter("left_port", "/dev/roboclaw_left")
        self.declare_parameter("right_port", "/dev/roboclaw_right")
        self.declare_parameter("baudrate", 38400)
        self.declare_parameter("serial_timeout_s", 0.05)
        self.declare_parameter("require_ack", True)
        self.declare_parameter("mock_mode", True)
        self.declare_parameter("left_address", 128)
        self.declare_parameter("right_address", 128)
        self.declare_parameter("wheel_radius_m", 0.0762)
        self.declare_parameter("wheel_base_m", 0.36)
        self.declare_parameter("robot_width_m", 0.32)
        self.declare_parameter("qpps_per_rad_per_sec", 1000.0)
        self.declare_parameter("max_wheel_rad_per_sec", 6.0)
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("battery_publish_rate_hz", 1.0)
        self.declare_parameter("feedback_report_period_s", 5.0)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("invert_front_left", 1.0)
        self.declare_parameter("invert_front_right", 1.0)
        self.declare_parameter("invert_rear_left", 1.0)
        self.declare_parameter("invert_rear_right", 1.0)
        self.declare_parameter("front_left_output", "left_m2")
        self.declare_parameter("front_right_output", "right_m1")
        self.declare_parameter("rear_left_output", "left_m1")
        self.declare_parameter("rear_right_output", "right_m2")

        self.left_address = int(self.get_parameter("left_address").value)
        self.right_address = int(self.get_parameter("right_address").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius_m").value)
        self.wheel_base = float(self.get_parameter("wheel_base_m").value)
        self.robot_width = float(self.get_parameter("robot_width_m").value)
        self.qpps_per_rad_per_sec = float(self.get_parameter("qpps_per_rad_per_sec").value)
        self.max_wheel_rad_per_sec = float(self.get_parameter("max_wheel_rad_per_sec").value)
        self.cmd_timeout_s = float(self.get_parameter("cmd_timeout_s").value)
        self.battery_publish_rate_hz = float(self.get_parameter("battery_publish_rate_hz").value)
        self.feedback_report_period_s = float(
            self.get_parameter("feedback_report_period_s").value
        )
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.odom_frame_id = str(self.get_parameter("odom_frame_id").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        if self.qpps_per_rad_per_sec <= 0.0:
            raise ValueError("qpps_per_rad_per_sec must be greater than zero")
        if self.wheel_radius <= 0.0:
            raise ValueError("wheel_radius_m must be greater than zero")
        if self.wheel_base + self.robot_width <= 0.0:
            raise ValueError("wheel_base_m + robot_width_m must be greater than zero")

        self.invert = {
            "front_left": float(self.get_parameter("invert_front_left").value),
            "front_right": float(self.get_parameter("invert_front_right").value),
            "rear_left": float(self.get_parameter("invert_rear_left").value),
            "rear_right": float(self.get_parameter("invert_rear_right").value),
        }
        self.motor_outputs = {
            "front_left": str(self.get_parameter("front_left_output").value),
            "front_right": str(self.get_parameter("front_right_output").value),
            "rear_left": str(self.get_parameter("rear_left_output").value),
            "rear_right": str(self.get_parameter("rear_right_output").value),
        }

        mock = bool(self.get_parameter("mock_mode").value)
        baudrate = int(self.get_parameter("baudrate").value)
        timeout = float(self.get_parameter("serial_timeout_s").value)
        require_ack = bool(self.get_parameter("require_ack").value)
        self.left_driver = RoboClaw(
            str(self.get_parameter("left_port").value),
            baudrate,
            timeout,
            mock,
            require_ack,
            self.get_logger(),
        )
        self.right_driver = RoboClaw(
            str(self.get_parameter("right_port").value),
            baudrate,
            timeout,
            mock,
            require_ack,
            self.get_logger(),
        )

        self.last_cmd_time = self.get_clock().now()
        self.last_cmd = Twist()
        self.current_wheels = WheelSpeeds()
        self.measured_wheels = WheelSpeeds()
        self.feedback_attempts = {name: 0 for name in self.current_wheels.__dict__}
        self.feedback_failures = {name: 0 for name in self.current_wheels.__dict__}
        self.last_feedback_report = time.monotonic()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_odom_time = self.get_clock().now()
        self.last_joint_time = self.get_clock().now()
        self.wheel_positions = WheelSpeeds()

        self.cmd_sub = self.create_subscription(Twist, "cmd_vel", self.cmd_vel_callback, 10)
        self.wheel_pub = self.create_publisher(Float32MultiArray, "wheel_speeds", 10)
        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.battery_pub = self.create_publisher(BatteryState, "battery_state", 10)
        self.roboclaw_battery_pub = self.create_publisher(
            Float32MultiArray,
            "roboclaw/battery_voltages",
            10,
        )
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.timer = self.create_timer(0.02, self.update)
        if self.battery_publish_rate_hz > 0.0:
            self.battery_timer = self.create_timer(
                1.0 / self.battery_publish_rate_hz,
                self.publish_battery_state,
            )
        self.get_logger().info(f"Wheel motor output map: {self.motor_outputs}")
        self.get_logger().info("RoboClaw mecanum node started with encoder-based feedback")

    def destroy_node(self):
        self.stop_all()
        self.left_driver.close()
        self.right_driver.close()
        super().destroy_node()

    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()
        self.current_wheels = self.twist_to_wheels(msg)
        self.send_wheel_speeds(self.current_wheels)
        self.publish_wheel_speeds(self.current_wheels)

    def update(self):
        now = self.get_clock().now()
        elapsed_since_cmd = (now - self.last_cmd_time).nanoseconds / 1e9
        if elapsed_since_cmd > self.cmd_timeout_s:
            if any(abs(v) > 1e-6 for v in self.current_wheels.__dict__.values()):
                self.current_wheels = WheelSpeeds()
                self.last_cmd = Twist()
                self.stop_all()
                self.publish_wheel_speeds(self.current_wheels)

        self.read_encoder_feedback()
        self.publish_joint_state(now)
        self.publish_measured_odometry(now)
        self.report_feedback_health()

    def read_encoder_feedback(self):
        if self.left_driver.mock and self.right_driver.mock:
            return

        left_m1, left_m2 = self.left_driver.read_motor_speeds(self.left_address)
        right_m1, right_m2 = self.right_driver.read_motor_speeds(self.right_address)
        output_qpps = {
            "left_m1": left_m1,
            "left_m2": left_m2,
            "right_m1": right_m1,
            "right_m2": right_m2,
        }

        for wheel_name, output_name in self.motor_outputs.items():
            self.feedback_attempts[wheel_name] += 1
            qpps = output_qpps.get(output_name)
            if qpps is None:
                self.feedback_failures[wheel_name] += 1
                continue

            # The output command uses this factor, so applying it again converts
            # encoder/motor sign back to the logical wheel convention.
            logical_rad_s = (
                float(qpps) / self.qpps_per_rad_per_sec * self.invert[wheel_name]
            )
            setattr(self.measured_wheels, wheel_name, logical_rad_s)

    def report_feedback_health(self):
        if self.feedback_report_period_s <= 0.0:
            return
        now = time.monotonic()
        if now - self.last_feedback_report < self.feedback_report_period_s:
            return
        self.last_feedback_report = now

        reports = []
        has_failure = False
        for name in self.feedback_attempts:
            attempts = self.feedback_attempts[name]
            failures = self.feedback_failures[name]
            if attempts == 0:
                continue
            has_failure = has_failure or failures > 0
            reports.append(f"{name}={100.0 * failures / attempts:.1f}% ({failures}/{attempts})")
        if has_failure:
            self.get_logger().warning(
                "Encoder feedback read failure rate (holding last valid value): "
                + ", ".join(reports)
            )

    def twist_to_wheels(self, msg: Twist) -> WheelSpeeds:
        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        wz = float(msg.angular.z)
        k = (self.wheel_base + self.robot_width) / 2.0
        r = self.wheel_radius

        speeds = WheelSpeeds(
            front_left=(vx - vy - k * wz) / r,
            front_right=(vx + vy + k * wz) / r,
            rear_left=(vx + vy - k * wz) / r,
            rear_right=(vx - vy + k * wz) / r,
        )
        return self.limit_and_apply_inversion(speeds)

    def limit_and_apply_inversion(self, speeds: WheelSpeeds) -> WheelSpeeds:
        values = {
            "front_left": speeds.front_left * self.invert["front_left"],
            "front_right": speeds.front_right * self.invert["front_right"],
            "rear_left": speeds.rear_left * self.invert["rear_left"],
            "rear_right": speeds.rear_right * self.invert["rear_right"],
        }
        max_abs = max(abs(value) for value in values.values())
        if max_abs > self.max_wheel_rad_per_sec:
            scale = self.max_wheel_rad_per_sec / max_abs
            values = {key: value * scale for key, value in values.items()}

        return WheelSpeeds(**values)

    def wheel_rad_s_to_qpps(self, wheel_rad_s: float) -> int:
        return int(round(wheel_rad_s * self.qpps_per_rad_per_sec))

    def send_wheel_speeds(self, speeds: WheelSpeeds):
        outputs = {
            "left_m1": 0,
            "left_m2": 0,
            "right_m1": 0,
            "right_m2": 0,
        }
        wheel_speeds = {
            "front_left": speeds.front_left,
            "front_right": speeds.front_right,
            "rear_left": speeds.rear_left,
            "rear_right": speeds.rear_right,
        }

        for wheel_name, wheel_speed in wheel_speeds.items():
            output_name = self.motor_outputs[wheel_name]
            if output_name not in outputs:
                self.get_logger().error(
                    f"Invalid motor output '{output_name}' for {wheel_name}. "
                    "Use one of: left_m1, left_m2, right_m1, right_m2."
                )
                continue
            outputs[output_name] = self.wheel_rad_s_to_qpps(wheel_speed)

        self.left_driver.set_motor_speeds(self.left_address, outputs["left_m1"], outputs["left_m2"])
        self.right_driver.set_motor_speeds(self.right_address, outputs["right_m1"], outputs["right_m2"])

    def stop_all(self):
        try:
            self.left_driver.set_motor_speeds(self.left_address, 0, 0)
            self.right_driver.set_motor_speeds(self.right_address, 0, 0)
        except Exception as exc:  # pragma: no cover - defensive shutdown path
            self.get_logger().error(f"Failed to stop RoboClaw drivers: {exc}")

    def publish_wheel_speeds(self, speeds: WheelSpeeds):
        msg = Float32MultiArray()
        msg.data = [speeds.front_left, speeds.front_right, speeds.rear_left, speeds.rear_right]
        self.wheel_pub.publish(msg)

    def publish_battery_state(self):
        left_voltage = self.left_driver.read_main_battery_voltage(self.left_address)
        right_voltage = self.right_driver.read_main_battery_voltage(self.right_address)
        voltages = [voltage for voltage in [left_voltage, right_voltage] if voltage is not None]
        if not voltages:
            return

        voltage_msg = Float32MultiArray()
        voltage_msg.data = [
            float("nan") if left_voltage is None else left_voltage,
            float("nan") if right_voltage is None else right_voltage,
        ]
        self.roboclaw_battery_pub.publish(voltage_msg)

        battery = BatteryState()
        battery.header.stamp = self.get_clock().now().to_msg()
        battery.header.frame_id = self.base_frame_id
        battery.voltage = min(voltages)
        battery.present = True
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self.battery_pub.publish(battery)

    def publish_joint_state(self, now):
        dt = (now - self.last_joint_time).nanoseconds / 1e9
        self.last_joint_time = now
        if dt > 0.0:
            self.wheel_positions.front_left += self.measured_wheels.front_left * dt
            self.wheel_positions.front_right += self.measured_wheels.front_right * dt
            self.wheel_positions.rear_left += self.measured_wheels.rear_left * dt
            self.wheel_positions.rear_right += self.measured_wheels.rear_right * dt

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = ["front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint"]
        msg.position = [
            self.wheel_positions.front_left,
            self.wheel_positions.front_right,
            self.wheel_positions.rear_left,
            self.wheel_positions.rear_right,
        ]
        msg.velocity = [
            self.measured_wheels.front_left,
            self.measured_wheels.front_right,
            self.measured_wheels.rear_left,
            self.measured_wheels.rear_right,
        ]
        self.joint_pub.publish(msg)

    def publish_measured_odometry(self, now):
        dt = (now - self.last_odom_time).nanoseconds / 1e9
        self.last_odom_time = now
        if dt <= 0.0:
            return

        fl = self.measured_wheels.front_left
        fr = self.measured_wheels.front_right
        rl = self.measured_wheels.rear_left
        rr = self.measured_wheels.rear_right
        k = (self.wheel_base + self.robot_width) / 2.0
        vx = self.wheel_radius * (fl + fr + rl + rr) / 4.0
        vy = self.wheel_radius * (-fl + fr + rl - rr) / 4.0
        wz = self.wheel_radius * (-fl + fr - rl + rr) / (4.0 * k)
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (vx * cos_yaw - vy * sin_yaw) * dt
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt
        self.yaw = self.normalize_angle(self.yaw + wz * dt)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame_id
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node: Optional[RoboClawMecanumNode] = None
    try:
        node = RoboClawMecanumNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
