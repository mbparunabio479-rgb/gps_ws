"""ROS 2 /cmd_vel to ESP32-S3 framed PySerial bridge with heartbeat & safety."""

import json
import math
import time
from typing import Optional

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
import serial
from std_msgs.msg import Bool, String

from irc_gps_navigation.navigation_state_machine import ACTIVE_MOTION_STATES, NavState
from irc_gps_navigation.serial_protocol import (
    FLAG_CLEAR_ESTOP,
    FLAG_ESTOP,
    FLAG_NONE,
    MODE_AUTONOMOUS,
    MODE_MANUAL,
    encode_command_frame,
    parse_status_line,
)


class SerialBridgeNode(Node):
    """Converts ROS 2 /cmd_vel Twist into CRC-protected ESP32-S3 serial frames."""

    def __init__(self) -> None:
        super().__init__('serial_bridge')

        self.declare_parameter('esp32_port', '/dev/ttyUSB0')
        self.declare_parameter('esp32_baud', 115200)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('esp32_rx_timeout', 1.0)
        self.declare_parameter('reconnect_interval_sec', 2.0)
        self.declare_parameter('teleop_passthrough', False)

        # Independently calibrated linear & angular scaling factors
        self.declare_parameter('linear_cmd_scale', 1.0)
        self.declare_parameter('angular_cmd_scale', 1.0)
        self.declare_parameter('max_linear_speed', 0.30)
        self.declare_parameter('max_angular_speed', 0.30)
        self.declare_parameter('wheel_separation', 0.5356)
        self.declare_parameter('estop_clear_burst_sec', 1.0)
        self.declare_parameter('invert_linear', False)
        self.declare_parameter('invert_angular', False)

        self.port = str(self.get_parameter('esp32_port').value)
        self.baud = int(self.get_parameter('esp32_baud').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        rate_hz = float(self.get_parameter('send_rate_hz').value)
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.esp32_rx_timeout = float(self.get_parameter('esp32_rx_timeout').value)
        self.reconnect_interval_sec = float(
            self.get_parameter('reconnect_interval_sec').value
        )
        self.teleop_passthrough = bool(self.get_parameter('teleop_passthrough').value)

        self.linear_cmd_scale = float(self.get_parameter('linear_cmd_scale').value)
        self.angular_cmd_scale = float(self.get_parameter('angular_cmd_scale').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.estop_clear_burst_sec = float(self.get_parameter('estop_clear_burst_sec').value)
        self.invert_linear = bool(self.get_parameter('invert_linear').value)
        self.invert_angular = bool(self.get_parameter('invert_angular').value)

        self._ser: Optional[serial.Serial] = None
        self._last_connect_attempt = 0.0
        self._seq = 0
        self._latest_lin = 0.0
        self._latest_ang = 0.0
        self._last_cmd_time = -1.0
        self._nav_state = NavState.WAITING_FOR_SENSORS.value
        self._clear_estop_until = -1.0  # send CLEAR_ESTOP for a short burst after operator reset
        self._last_rx_stat_time = -1.0

        self.conn_pub = self.create_publisher(Bool, '/esp32/connected', 10)
        self.status_pub = self.create_publisher(String, '/esp32/status', 10)

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(String, '/navigation/state', self._on_nav_state, 10)
        self.create_subscription(String, '/navigation/command', self._on_nav_cmd, 10)

        self._timer = self.create_timer(1.0 / max(5.0, rate_hz), self._tick)

        self.get_logger().info(
            f'ESP32 serial_bridge started (port={self.port}, baud={self.baud}, dry_run={self.dry_run})'
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        lin = float(msg.linear.x)
        ang = float(msg.angular.z)
        if not (math.isfinite(lin) and math.isfinite(ang)):
            lin, ang = 0.0, 0.0
        self._latest_lin = lin
        self._latest_ang = ang
        self._last_cmd_time = time.monotonic()

    def _on_nav_state(self, msg: String) -> None:
        new_state = msg.data.strip()
        if (
            self._nav_state == NavState.EMERGENCY_STOP.value
            and new_state != NavState.EMERGENCY_STOP.value
        ):
            # The FSM only leaves EMERGENCY_STOP via explicit operator reset (service OR topic).
            # Keying off this transition removes the race with /navigation/command RESET and
            # also covers the service path, which never reaches this node as a topic message.
            self._clear_estop_until = time.monotonic() + self.estop_clear_burst_sec
        self._nav_state = new_state

    def _on_nav_cmd(self, msg: String) -> None:
        if msg.data.strip().upper() == 'RESET':
            self._clear_estop_until = time.monotonic() + self.estop_clear_burst_sec

    def _twist_to_normalized(self, lin_x: float, ang_z: float) -> tuple[float, float]:
        lin_clamped = max(-self.max_linear_speed, min(self.max_linear_speed, lin_x))
        ang_clamped = max(-self.max_angular_speed, min(self.max_angular_speed, ang_z))

        lin_norm = (
            (lin_clamped / self.max_linear_speed) * self.linear_cmd_scale
            if self.max_linear_speed > 1e-6
            else 0.0
        )
        # Differential-drive kinematics: each wheel gets +/- angular.z * (track_width / 2) in m/s,
        # normalised by the SAME full-scale wheel speed as the linear term. (Previously angular
        # was normalised by max_angular_speed, so 0.3 rad/s commanded full-speed counter-rotation.)
        # angular_cmd_scale absorbs skid-steer slip: tune it on the bench (typically > 1.0).
        ang_norm = (
            (ang_clamped * 0.5 * self.wheel_separation / self.max_linear_speed)
            * self.angular_cmd_scale
            if self.max_linear_speed > 1e-6
            else 0.0
        )
        if self.invert_linear:
            lin_norm = -lin_norm
        if self.invert_angular:
            ang_norm = -ang_norm

        lin_norm = max(-1.0, min(1.0, lin_norm))
        ang_norm = max(-1.0, min(1.0, ang_norm))
        return lin_norm, ang_norm

    def _ensure_serial(self, now: float) -> bool:
        if self.dry_run:
            return False
        if self._ser is not None and self._ser.is_open:
            return True
        if now - self._last_connect_attempt < self.reconnect_interval_sec:
            return False
        self._last_connect_attempt = now
        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=0.01)
            self.get_logger().info(f'Connected to ESP32-S3 on {self.port} @ {self.baud}')
            return True
        except serial.SerialException as exc:
            self.get_logger().warn(
                f'Waiting for ESP32-S3 on {self.port}: {exc}', throttle_duration_sec=5.0
            )
            self._ser = None
            return False

    def _tick(self) -> None:
        now = time.monotonic()

        cmd_fresh = (
            self._last_cmd_time >= 0.0 and (now - self._last_cmd_time) <= self.cmd_vel_timeout
        )
        lin_x = self._latest_lin if cmd_fresh else 0.0
        ang_z = self._latest_ang if cmd_fresh else 0.0

        active_motion = self.teleop_passthrough or (
            self._nav_state in {s.value for s in ACTIVE_MOTION_STATES}
        )
        estop_flag = self._nav_state == NavState.EMERGENCY_STOP.value

        flags = FLAG_NONE
        if estop_flag:
            flags |= FLAG_ESTOP
        if not estop_flag and now <= self._clear_estop_until:
            flags |= FLAG_CLEAR_ESTOP

        # Only assert AUTONOMOUS mode when actively navigating, holding zero in nav, or teleop passthrough
        mode = MODE_AUTONOMOUS if (active_motion or self._nav_state in (
            NavState.VERIFYING_GOAL.value,
            NavState.GOAL_REACHED.value,
            NavState.READY_TO_START.value,
        )) else MODE_MANUAL

        if not active_motion:
            lin_x, ang_z = 0.0, 0.0

        lin_norm, ang_norm = self._twist_to_normalized(lin_x, ang_z)
        self._seq = (self._seq + 1) & 0xFFFF
        frame = encode_command_frame(self._seq, mode, lin_norm, ang_norm, flags)

        if self.dry_run:
            conn_msg = Bool()
            conn_msg.data = True
            self.conn_pub.publish(conn_msg)
            if active_motion:
                self.get_logger().info(
                    f'[DRY_RUN] TX -> {frame.decode("ascii").strip()}',
                    throttle_duration_sec=0.5,
                )
            return

        if not self._ensure_serial(now):
            conn_msg = Bool()
            conn_msg.data = False
            self.conn_pub.publish(conn_msg)
            return

        try:
            self._ser.write(frame)
            while self._ser.in_waiting > 0:
                raw_line = self._ser.readline().decode('ascii', errors='replace').strip()
                if not raw_line:
                    continue
                if raw_line.startswith('#'):
                    self.get_logger().debug(f'ESP32: {raw_line}')
                    continue
                stat = parse_status_line(raw_line)
                if stat is not None:
                    self._last_rx_stat_time = now
                    st_msg = String()
                    st_msg.data = json.dumps({
                        'seq': stat.seq,
                        'active_mode': 'AUTO' if stat.active_mode == MODE_AUTONOMOUS else 'MANUAL',
                        'estop': stat.estop,
                        'ros_ok': stat.ros_ok,
                        'ps5_ok': stat.ps5_ok,
                        'left_pwm': stat.left_pwm,
                        'right_pwm': stat.right_pwm,
                    })
                    self.status_pub.publish(st_msg)
        except serial.SerialException as exc:
            self.get_logger().error(f'ESP32 serial I/O error: {exc}')
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

        esp_alive = (
            self._ser is not None
            and self._ser.is_open
            and self._last_rx_stat_time >= 0.0
            and (now - self._last_rx_stat_time) <= self.esp32_rx_timeout
        )
        conn_msg = Bool()
        conn_msg.data = esp_alive
        self.conn_pub.publish(conn_msg)

    def shutdown(self) -> None:
        if self._ser is not None and self._ser.is_open:
            try:
                stop_frame = encode_command_frame(
                    self._seq + 1, MODE_MANUAL, 0.0, 0.0, FLAG_NONE
                )
                self._ser.write(stop_frame)
                self._ser.flush()
                self._ser.close()
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
