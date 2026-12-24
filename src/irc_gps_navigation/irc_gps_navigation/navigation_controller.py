"""Stage 1 GPS + Pixhawk waypoint navigation controller node and control law."""

from collections import deque
from dataclasses import dataclass
import json
import math
from typing import Optional, Tuple

from geometry_msgs.msg import Point, PoseStamped, Twist
from mavros_msgs.srv import StreamRate
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool, Float64, String, UInt8
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from irc_gps_navigation.coordinate_converter import (
    CoordinateConverter,
    UTMCoordinate,
    validate_lat_lon,
)
from irc_gps_navigation.heading_controller import (
    HeadingController,
    HeadingParams,
    enu_yaw_to_compass_deg,
)
from irc_gps_navigation.localization_monitor import (
    LocalizationHealth,
    LocalizationMonitor,
    LocalizationParams,
)
from irc_gps_navigation.navigation_state_machine import (
    ACTIVE_MOTION_STATES,
    NavigationStateMachine,
    NavState,
    StateMachineParams,
)
from irc_gps_navigation.safety_manager import SafetyManager, SafetyParams


@dataclass
class NavigationControlParams:
    """Velocity and approach parameters for point-to-point navigation."""

    max_linear_speed: float = 0.30
    min_linear_speed: float = 0.05
    final_approach_distance: float = 2.0
    final_approach_speed: float = 0.08
    linear_kp: float = 0.5
    cosine_steering_scaling: bool = True


class NavigationControlLaw:
    """Pure Stage 1 differential-drive waypoint control law (unit-testable without ROS)."""

    def __init__(
        self,
        control_params: NavigationControlParams,
        heading_controller: HeadingController,
    ) -> None:
        self.params = control_params
        self.heading_ctrl = heading_controller

    def compute_desired_velocity(
        self,
        state: NavState,
        distance_m: float,
        heading_error_rad: float,
        dt: float,
    ) -> Tuple[float, float]:
        """Return raw (linear_x, angular_z) before safety clamping/ramping."""
        if state == NavState.ALIGNING_TO_GOAL:
            ang_z = self.heading_ctrl.compute_angular_command(
                heading_error_rad=heading_error_rad,
                dt=dt,
                is_aligning=True,
            )
            return 0.0, ang_z

        if state == NavState.MOVING_TO_GOAL:
            ang_z = self.heading_ctrl.compute_angular_command(
                heading_error_rad=heading_error_rad,
                dt=dt,
                is_aligning=False,
            )
            raw_lin = min(
                self.params.max_linear_speed,
                max(self.params.min_linear_speed, self.params.linear_kp * distance_m),
            )
            if self.params.cosine_steering_scaling:
                align_factor = max(0.2, math.cos(heading_error_rad))
                raw_lin *= align_factor
            raw_lin = max(self.params.min_linear_speed, raw_lin)
            return raw_lin, ang_z

        if state == NavState.FINAL_APPROACH:
            ang_z = self.heading_ctrl.compute_angular_command(
                heading_error_rad=heading_error_rad,
                dt=dt,
                is_aligning=False,
            )
            if self.params.final_approach_distance > 1e-3:
                ratio = min(1.0, max(0.0, distance_m / self.params.final_approach_distance))
            else:
                ratio = 1.0
            raw_lin = self.params.min_linear_speed + ratio * max(
                0.0, self.params.final_approach_speed - self.params.min_linear_speed
            )
            if self.params.cosine_steering_scaling:
                raw_lin *= max(0.3, math.cos(heading_error_rad))
            raw_lin = max(self.params.min_linear_speed, min(self.params.final_approach_speed, raw_lin))
            return raw_lin, ang_z

        self.heading_ctrl.reset()
        return 0.0, 0.0


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class GpsWaypointNavigatorNode(Node):
    """ROS 2 node orchestrating localization monitoring, FSM, control, and RViz markers."""

    def __init__(self) -> None:
        super().__init__('navigation_controller')

        # Declare configurable parameters
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('goal_tolerance', 0.50)
        self.declare_parameter('heading_tolerance_deg', 5.0)
        self.declare_parameter('realign_threshold_deg', 20.0)
        self.declare_parameter('angular_deadband_deg', 1.5)
        self.declare_parameter('max_linear_speed', 0.30)
        self.declare_parameter('min_linear_speed', 0.05)
        self.declare_parameter('max_angular_speed', 0.30)
        self.declare_parameter('min_effective_angular_speed', 0.12)
        self.declare_parameter('final_approach_distance', 2.0)
        self.declare_parameter('final_approach_speed', 0.08)
        self.declare_parameter('linear_kp', 0.5)
        self.declare_parameter('heading_kp', 0.8)
        self.declare_parameter('max_linear_accel', 0.40)
        self.declare_parameter('max_linear_decel', 0.80)
        self.declare_parameter('max_angular_accel', 0.80)
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('magnetic_declination_deg', 0.0)
        self.declare_parameter('position_update_timeout', 1.0)
        self.declare_parameter('imu_update_timeout', 0.5)
        self.declare_parameter('gga_quality_timeout', 2.0)
        self.declare_parameter('min_gps_quality', 'SINGLE_FIX')
        self.declare_parameter('max_position_covariance', 0.0)
        self.declare_parameter('require_explicit_gga_for_rtk', True)
        self.declare_parameter('goal_verification_duration', 3.0)
        self.declare_parameter('max_goal_verify_speed', 0.15)
        self.declare_parameter('rotation_timeout_sec', 30.0)
        self.declare_parameter('require_esp32_heartbeat', True)
        self.declare_parameter('esp32_heartbeat_timeout', 1.0)
        self.declare_parameter('gps_dropout_grace_sec', 3.0)
        self.declare_parameter('coast_max_speed', 0.15)
        self.declare_parameter('frame_id', 'odom')

        self.dry_run: bool = bool(self.get_parameter('dry_run').value)
        self.frame_id: str = str(self.get_parameter('frame_id').value)
        self.gps_dropout_grace_sec: float = max(
            0.0, float(self.get_parameter('gps_dropout_grace_sec').value)
        )
        self.coast_max_speed: float = max(
            0.0, float(self.get_parameter('coast_max_speed').value)
        )
        rate_hz: float = float(self.get_parameter('control_rate_hz').value)

        goal_tol = float(self.get_parameter('goal_tolerance').value)
        heading_tol_deg = float(self.get_parameter('heading_tolerance_deg').value)
        realign_deg = float(self.get_parameter('realign_threshold_deg').value)

        self.converter = CoordinateConverter()

        self.heading_ctrl = HeadingController(
            HeadingParams(
                yaw_offset_rad=math.radians(float(self.get_parameter('yaw_offset_deg').value)),
                magnetic_declination_rad=math.radians(
                    float(self.get_parameter('magnetic_declination_deg').value)
                ),
                heading_kp=float(self.get_parameter('heading_kp').value),
                max_angular_speed=float(self.get_parameter('max_angular_speed').value),
                min_effective_angular_speed=float(
                    self.get_parameter('min_effective_angular_speed').value
                ),
                angular_deadband_deg=float(self.get_parameter('angular_deadband_deg').value),
                heading_tolerance_deg=heading_tol_deg,
                realign_threshold_deg=realign_deg,
                max_angular_accel=float(self.get_parameter('max_angular_accel').value),
            )
        )

        self.loc_monitor = LocalizationMonitor(
            LocalizationParams(
                position_update_timeout=float(
                    self.get_parameter('position_update_timeout').value
                ),
                imu_update_timeout=float(self.get_parameter('imu_update_timeout').value),
                gga_quality_timeout=float(self.get_parameter('gga_quality_timeout').value),
                min_gps_quality=str(self.get_parameter('min_gps_quality').value),
                max_position_covariance=float(
                    self.get_parameter('max_position_covariance').value
                ),
                require_explicit_gga_for_rtk=bool(
                    self.get_parameter('require_explicit_gga_for_rtk').value
                ),
            )
        )

        self.safety = SafetyManager(
            SafetyParams(
                max_linear_speed=float(self.get_parameter('max_linear_speed').value),
                max_angular_speed=float(self.get_parameter('max_angular_speed').value),
                max_linear_accel=float(self.get_parameter('max_linear_accel').value),
                max_linear_decel=float(self.get_parameter('max_linear_decel').value),
                max_angular_accel=float(self.get_parameter('max_angular_accel').value),
                require_esp32_heartbeat=bool(
                    self.get_parameter('require_esp32_heartbeat').value
                ),
                esp32_heartbeat_timeout=float(
                    self.get_parameter('esp32_heartbeat_timeout').value
                ),
            )
        )

        self.fsm = NavigationStateMachine(
            StateMachineParams(
                goal_tolerance=goal_tol,
                final_approach_distance=float(
                    self.get_parameter('final_approach_distance').value
                ),
                heading_tolerance_rad=math.radians(heading_tol_deg),
                realign_threshold_rad=math.radians(realign_deg),
                goal_verification_duration=float(
                    self.get_parameter('goal_verification_duration').value
                ),
                max_goal_verify_speed=float(
                    self.get_parameter('max_goal_verify_speed').value
                ),
                rotation_timeout_sec=float(
                    self.get_parameter('rotation_timeout_sec').value
                ),
            ),
            log_fn=lambda msg: self.get_logger().info(msg),
        )

        self.control_law = NavigationControlLaw(
            NavigationControlParams(
                max_linear_speed=float(self.get_parameter('max_linear_speed').value),
                min_linear_speed=float(self.get_parameter('min_linear_speed').value),
                final_approach_distance=float(
                    self.get_parameter('final_approach_distance').value
                ),
                final_approach_speed=float(self.get_parameter('final_approach_speed').value),
                linear_kp=float(self.get_parameter('linear_kp').value),
            ),
            self.heading_ctrl,
        )

        # Goal storage
        self._goal_lat: Optional[float] = None
        self._goal_lon: Optional[float] = None
        self._goal_utm: Optional[UTMCoordinate] = None
        self._trail_points: deque = deque(maxlen=400)
        self._last_tick_sec: Optional[float] = None
        self._last_reported_goal_reached: bool = False
        self._last_valid_gps_sec: Optional[float] = None
        self._last_valid_local_xy: Optional[Tuple[float, float]] = None
        self._last_valid_goal_local_xy: Optional[Tuple[float, float]] = None
        self._start_local_xy: Optional[Tuple[float, float]] = None
        self._last_valid_distance_m: Optional[float] = None
        self._last_valid_target_heading: Optional[float] = None
        self._dr_local_xy: Optional[Tuple[float, float]] = None
        self._last_cmd_lin: float = 0.0

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.current_pose_pub = self.create_publisher(PoseStamped, '/gps/current_pose', 10)
        self.goal_pose_pub = self.create_publisher(PoseStamped, '/gps/goal_pose', 10)
        self.path_pub = self.create_publisher(Path, '/navigation/path', 10)
        self.dist_pub = self.create_publisher(Float64, '/navigation/distance_to_goal', 10)
        self.heading_err_pub = self.create_publisher(Float64, '/navigation/heading_error', 10)
        self.state_pub = self.create_publisher(String, '/navigation/state', 10)
        self.status_pub = self.create_publisher(String, '/navigation/status', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/navigation/markers', 10)

        # Subscribers (use qos_profile_sensor_data for MAVROS/sensor compatibility)
        self.create_subscription(NavSatFix, '/fix', self._on_gps, qos_profile_sensor_data)
        self.create_subscription(UInt8, '/gps/fix_quality', self._on_gga_quality, 10)
        self.create_subscription(UInt8, '/gps/satellites', self._on_sats, 10)
        self.create_subscription(Imu, '/mavros/imu/data', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/esp32/connected', self._on_esp32_conn, 10)
        self.create_subscription(NavSatFix, '/gps/set_goal', self._on_set_goal_msg, 10)
        self.create_subscription(String, '/navigation/command', self._on_command_msg, 10)

        # Services
        self.create_service(Trigger, '~/start', self._srv_start)
        self.create_service(Trigger, '~/stop', self._srv_stop)
        self.create_service(Trigger, '~/cancel', self._srv_cancel)
        self.create_service(Trigger, '~/estop', self._srv_estop)
        self.create_service(Trigger, '~/reset_estop', self._srv_reset_estop)

        # Keep ArduPilot MAVROS IMU stream alive at 30 Hz
        self._stream_rate_cli = self.create_client(StreamRate, '/mavros/set_stream_rate')
        self._initial_stream_rate_sent = False
        self._last_stream_req_sec = 0.0

        self._sats: int = 0
        self._timer = self.create_timer(1.0 / max(1.0, rate_hz), self._control_loop)

        self.get_logger().info(
            f'QBotix Ares Navigation Controller started (dry_run={self.dry_run}, '
            f'goal_tolerance={goal_tol:.2f} m, min_gps_quality={self.loc_monitor.params.min_gps_quality})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    # Sensor & command callbacks
    # ------------------------------------------------------------------

    def _on_gps(self, msg: NavSatFix) -> None:
        # Use local ROS receipt time for liveness timeout so FCU/driver clock skew
        # cannot cause false stale triggers; still validate finite coordinates.
        stamp = self._now_sec()
        self.loc_monitor.update_gps(
            latitude=msg.latitude,
            longitude=msg.longitude,
            altitude=msg.altitude,
            navsat_status=msg.status.status,
            covariance_xx=msg.position_covariance[0],
            covariance_yy=msg.position_covariance[4],
            covariance_type=msg.position_covariance_type,
            stamp_sec=stamp,
        )

    def _on_gga_quality(self, msg: UInt8) -> None:
        self.loc_monitor.update_gga_quality(
            quality_code=int(msg.data),
            stamp_sec=self._now_sec(),
            satellites=self._sats,
        )

    def _on_sats(self, msg: UInt8) -> None:
        self._sats = int(msg.data)

    def _on_imu(self, msg: Imu) -> None:
        # Use local ROS receipt time for liveness timeout (MAVROS FCU timesync can
        # lag behind host clock when FCU has no direct GPS PPS).
        stamp = self._now_sec()
        try:
            self.loc_monitor.update_imu_quaternion(
                qx=msg.orientation.x,
                qy=msg.orientation.y,
                qz=msg.orientation.z,
                qw=msg.orientation.w,
                yaw_rate_rad_s=msg.angular_velocity.z,
                stamp_sec=stamp,
            )
        except ValueError as exc:
            self.get_logger().warn(f'Invalid IMU quaternion: {exc}', throttle_duration_sec=2.0)

    def _on_odom(self, msg: Odometry) -> None:
        stamp = _stamp_to_sec(msg.header.stamp)
        if stamp <= 0.0:
            stamp = self._now_sec()
        self.loc_monitor.update_odometry_speed(
            vx=msg.twist.twist.linear.x,
            vy=msg.twist.twist.linear.y,
            stamp_sec=stamp,
        )

    def _on_esp32_conn(self, msg: Bool) -> None:
        self.safety.update_esp32_status(bool(msg.data), self._now_sec())

    def _on_set_goal_msg(self, msg: NavSatFix) -> None:
        self.set_goal(msg.latitude, msg.longitude)

    def _on_command_msg(self, msg: String) -> None:
        cmd = msg.data.strip()
        upper = cmd.upper()
        if upper.startswith('SET_GOAL'):
            parts = cmd.split()
            if len(parts) == 3:
                try:
                    self.set_goal(float(parts[1]), float(parts[2]))
                except ValueError as exc:
                    self.get_logger().error(f'Invalid SET_GOAL command "{cmd}": {exc}')
            else:
                self.get_logger().error(f'Expected "SET_GOAL <lat> <lon>", got "{cmd}"')
        elif upper == 'START':
            self.start_navigation()
        elif upper == 'STOP':
            self.stop_navigation('User STOP command')
        elif upper == 'CANCEL':
            self.cancel_goal()
        elif upper == 'ESTOP':
            self.trigger_estop('User ESTOP command')
        elif upper == 'RESET':
            self.reset_estop()
        else:
            self.get_logger().warn(f'Unknown /navigation/command: "{cmd}"')

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------

    def _srv_start(self, _req, resp):
        ok, msg = self.start_navigation()
        resp.success = ok
        resp.message = msg
        return resp

    def _srv_stop(self, _req, resp):
        self.stop_navigation('Service stop')
        resp.success = True
        resp.message = 'Rover stopped'
        return resp

    def _srv_cancel(self, _req, resp):
        self.cancel_goal()
        resp.success = True
        resp.message = 'Goal cancelled'
        return resp

    def _srv_estop(self, _req, resp):
        self.trigger_estop('Service E-STOP')
        resp.success = True
        resp.message = 'EMERGENCY STOP latched'
        return resp

    def _srv_reset_estop(self, _req, resp):
        self.reset_estop()
        resp.success = True
        resp.message = 'E-STOP / failure cleared; rover disarmed'
        return resp

    # ------------------------------------------------------------------
    # Goal & operational commands
    # ------------------------------------------------------------------

    def set_goal(self, latitude: float, longitude: float) -> Tuple[bool, str]:
        try:
            validate_lat_lon(latitude, longitude)
            goal_utm = self.converter.latlon_to_utm(latitude, longitude)
        except ValueError as exc:
            self.get_logger().error(f'Rejected invalid goal ({latitude}, {longitude}): {exc}')
            return False, str(exc)

        self._goal_lat = latitude
        self._goal_lon = longitude
        self._goal_utm = goal_utm
        self._last_reported_goal_reached = False
        self._start_local_xy = None
        self._last_valid_goal_local_xy = None
        self._dr_local_xy = None
        gps = self.loc_monitor.latest_gps
        if gps is not None and self.loc_monitor.evaluate(self._now_sec()).gps_valid:
            if not self.converter.has_origin:
                self.converter.set_origin_from_latlon(gps.latitude, gps.longitude)
            lx, ly = self.converter.to_local_enu(gps.latitude, gps.longitude)
            cur_u, goal_u, _ = self.converter.project_pair_consistent_utm(
                gps.latitude, gps.longitude, latitude, longitude
            )
            dx, dy, _ = self.converter.compute_vector_and_distance(
                cur_u.easting, cur_u.northing, goal_u.easting, goal_u.northing
            )
            self._start_local_xy = (lx, ly)
            self._last_valid_local_xy = (lx, ly)
            self._last_valid_goal_local_xy = (lx + dx, ly + dy)
        self.safety.disarm()
        self.fsm.set_goal(self._now_sec())
        self.get_logger().info(
            f'Goal received: Lat={latitude:.8f}, Lon={longitude:.8f} '
            f'(UTM {goal_utm.zone_number}{goal_utm.zone_letter}: '
            f'E={goal_utm.easting:.3f}, N={goal_utm.northing:.3f})'
        )
        return True, 'Goal set'

    def start_navigation(self) -> Tuple[bool, str]:
        now = self._now_sec()
        if self.safety.estop_active:
            return False, f'Cannot start while E-STOP active: {self.safety.estop_reason}'
        if self._goal_lat is None or self._goal_lon is None:
            return False, 'No goal set'
        health = self.loc_monitor.evaluate(now)
        if not (health.gps_valid and health.imu_valid and health.gps_quality_ok):
            return False, f'Sensors/GPS quality not ready: {health.failure_reason}'
        esp_ok, esp_msg = self.safety.is_esp32_healthy(now, self.dry_run)
        if not esp_ok:
            return False, esp_msg
        if not self.fsm.request_start(now):
            return False, f'Cannot start from state {self.fsm.state.value}'
        self.safety.arm()
        self.get_logger().info('Autonomous navigation ARMED and STARTED.')
        return True, 'Navigation started'

    def stop_navigation(self, reason: str = 'Stopped') -> None:
        self.safety.disarm()
        self.fsm.request_stop(self._now_sec(), reason)
        self._publish_zero_cmd()

    def cancel_goal(self) -> None:
        self._goal_lat = None
        self._goal_lon = None
        self._goal_utm = None
        self._start_local_xy = None
        self._last_valid_goal_local_xy = None
        self._dr_local_xy = None
        self.safety.disarm()
        self.fsm.request_cancel(self._now_sec())
        self._publish_zero_cmd()
        empty_path = Path()
        empty_path.header.stamp = self.get_clock().now().to_msg()
        empty_path.header.frame_id = self.frame_id
        self.path_pub.publish(empty_path)

    def trigger_estop(self, reason: str) -> None:
        self.safety.trigger_estop(reason)
        self.fsm.trigger_estop(self._now_sec(), reason)
        self._publish_zero_cmd()
        self.get_logger().error(f'EMERGENCY STOP TRIGGERED: {reason}')

    def reset_estop(self) -> None:
        self.safety.reset_estop()
        self.fsm.reset_from_estop_or_failure(self._now_sec())
        self._publish_zero_cmd()
        self.get_logger().info('E-STOP/Failure cleared. Rover disarmed; re-enter/start to move.')

    def _publish_zero_cmd(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def _control_loop(self) -> None:
        now = self._now_sec()
        dt = 0.0 if self._last_tick_sec is None else max(0.0, min(0.5, now - self._last_tick_sec))
        self._last_tick_sec = now

        health: LocalizationHealth = self.loc_monitor.evaluate(now)
        if ((not self._initial_stream_rate_sent) or (not health.imu_valid)) and (
            now - self._last_stream_req_sec > 5.0
        ):
            self._last_stream_req_sec = now
            if self._stream_rate_cli.service_is_ready():
                req = StreamRate.Request()
                req.stream_id = 0
                req.message_rate = 30
                req.on_off = True
                self._stream_rate_cli.call_async(req)
                self._initial_stream_rate_sent = True
        esp_ok, esp_reason = self.safety.is_esp32_healthy(now, self.dry_run)

        current_yaw: Optional[float] = None
        if health.imu_valid and self.loc_monitor.latest_imu is not None:
            current_yaw = self.heading_ctrl.process_imu_yaw(
                self.loc_monitor.latest_imu.raw_yaw_enu_rad
            )

        local_x: Optional[float] = None
        local_y: Optional[float] = None
        goal_local_x: Optional[float] = None
        goal_local_y: Optional[float] = None
        distance_m: Optional[float] = None
        target_heading: Optional[float] = None
        heading_error: Optional[float] = None

        gps = self.loc_monitor.latest_gps
        if health.gps_valid and gps is not None:
            if not self.converter.has_origin:
                origin_utm = self.converter.set_origin_from_latlon(gps.latitude, gps.longitude)
                self.get_logger().info(
                    f'Fixed local ENU origin: UTM {origin_utm.zone_number}{origin_utm.zone_letter} '
                    f'E={origin_utm.easting:.3f}, N={origin_utm.northing:.3f}'
                )
            local_x, local_y = self.converter.to_local_enu(gps.latitude, gps.longitude)
            self._trail_points.append((local_x, local_y))

            if self._goal_lat is not None and self._goal_lon is not None:
                cur_utm, goal_utm, crossed = self.converter.project_pair_consistent_utm(
                    gps.latitude, gps.longitude, self._goal_lat, self._goal_lon
                )
                if crossed:
                    self.get_logger().warn(
                        'Goal crosses UTM zone/hemisphere boundary; using consistent '
                        f'zone {cur_utm.zone_number}{cur_utm.zone_letter}.',
                        throttle_duration_sec=30.0,
                    )
                dx, dy, distance_m = self.converter.compute_vector_and_distance(
                    cur_utm.easting, cur_utm.northing, goal_utm.easting, goal_utm.northing
                )
                goal_local_x = local_x + dx
                goal_local_y = local_y + dy
                target_heading = self.heading_ctrl.compute_target_heading(dx, dy)
                self._last_valid_gps_sec = now
                self._last_valid_local_xy = (local_x, local_y)
                self._last_valid_goal_local_xy = (goal_local_x, goal_local_y)
                if self._start_local_xy is None:
                    self._start_local_xy = (local_x, local_y)
                self._dr_local_xy = (local_x, local_y)
                self._last_valid_distance_m = distance_m
                self._last_valid_target_heading = target_heading
                if current_yaw is not None:
                    heading_error = self.heading_ctrl.compute_heading_error(
                        target_heading, current_yaw
                    )
            else:
                self._last_valid_local_xy = (local_x, local_y)
                self._dr_local_xy = (local_x, local_y)

        coasting_on_imu = False
        gps_dropout_sec = 0.0
        if (
            not (health.gps_valid and health.gps_quality_ok)
            and self.safety.armed
            and not self.safety.estop_active
            and self.fsm.state in ACTIVE_MOTION_STATES
            and health.imu_valid
            and current_yaw is not None
            and self._last_valid_gps_sec is not None
            and self._last_valid_goal_local_xy is not None
            and self.gps_dropout_grace_sec > 0.0
            and (now - self._last_valid_gps_sec) <= self.gps_dropout_grace_sec
        ):
            coasting_on_imu = True
            gps_dropout_sec = now - self._last_valid_gps_sec
            # Bounded dead-reckoning using commanded forward velocity + Pixhawk ENU yaw
            base_xy = self._dr_local_xy or self._last_valid_local_xy
            if base_xy is not None:
                est_x = base_xy[0] + self._last_cmd_lin * math.cos(current_yaw) * dt
                est_y = base_xy[1] + self._last_cmd_lin * math.sin(current_yaw) * dt
                self._dr_local_xy = (est_x, est_y)
                local_x, local_y = est_x, est_y
                goal_local_x, goal_local_y = self._last_valid_goal_local_xy
                dx, dy, distance_m = self.converter.compute_vector_and_distance(
                    local_x, local_y, goal_local_x, goal_local_y
                )
                target_heading = self.heading_ctrl.compute_target_heading(dx, dy)
                heading_error = self.heading_ctrl.compute_heading_error(
                    target_heading, current_yaw
                )
                self.get_logger().warn(
                    f'GPS dropout ({gps_dropout_sec:.1f}s / {self.gps_dropout_grace_sec:.1f}s): '
                    f'dead-reckoning on straight path + Pixhawk yaw (dist={distance_m:.2f} m).',
                    throttle_duration_sec=1.0,
                )
            else:
                coasting_on_imu = False
        elif not health.gps_valid and self._last_valid_goal_local_xy is not None:
            # Keep cached goal visible in RViz even when stopped/waiting
            goal_local_x, goal_local_y = self._last_valid_goal_local_xy
            if self._last_valid_local_xy is not None:
                local_x, local_y = self._last_valid_local_xy

        combined_failure = health.failure_reason
        if not esp_ok:
            combined_failure = f'{combined_failure}; {esp_reason}' if combined_failure else esp_reason

        state = self.fsm.step(
            now_sec=now,
            sensors_available=health.sensors_available,
            sensors_valid=((health.gps_valid or coasting_on_imu) and health.imu_valid),
            gps_quality_ok=(health.gps_quality_ok or coasting_on_imu),
            esp32_ok=esp_ok,
            distance_m=distance_m,
            heading_error_rad=heading_error,
            rover_speed_mps=self.loc_monitor.latest_odom_speed_mps,
            failure_reason=combined_failure,
        )

        if state == NavState.SENSOR_FAILURE:
            self.safety.disarm()

        if state == NavState.GOAL_REACHED and not self._last_reported_goal_reached:
            self._last_reported_goal_reached = True
            self.safety.disarm()
            dist_str = f'{distance_m:.4f}' if distance_m is not None else 'N/A'
            self.get_logger().info(
                f'GOAL REACHED! Verified final distance = {dist_str} m '
                f'(tolerance={self.fsm.params.goal_tolerance:.3f} m, '
                f'quality={health.gps_quality_label})'
            )

        allow_motion, _ = self.safety.check_motion_allowed(
            health, now, self.dry_run, allow_gps_coast=coasting_on_imu
        )
        if distance_m is not None and heading_error is not None:
            raw_lin, raw_ang = self.control_law.compute_desired_velocity(
                state=state,
                distance_m=distance_m,
                heading_error_rad=heading_error,
                dt=dt,
            )
            if coasting_on_imu:
                raw_lin = min(raw_lin, self.coast_max_speed)
        else:
            raw_lin, raw_ang = 0.0, 0.0

        cmd_lin, cmd_ang = self.safety.filter_command(
            desired_linear=raw_lin,
            desired_angular=raw_ang,
            dt=dt,
            allow_motion=allow_motion,
        )
        self._last_cmd_lin = cmd_lin

        twist = Twist()
        twist.linear.x = cmd_lin
        twist.angular.z = cmd_ang
        self.cmd_vel_pub.publish(twist)

        self._publish_telemetry(
            now=now,
            state=state,
            health=health,
            local_x=local_x,
            local_y=local_y,
            goal_local_x=goal_local_x,
            goal_local_y=goal_local_y,
            current_yaw=current_yaw,
            target_heading=target_heading,
            distance_m=distance_m,
            heading_error=heading_error,
            cmd_lin=cmd_lin,
            cmd_ang=cmd_ang,
            coasting_on_imu=coasting_on_imu,
            gps_dropout_sec=gps_dropout_sec,
        )

    def _publish_telemetry(
        self,
        now: float,
        state: NavState,
        health: LocalizationHealth,
        local_x: Optional[float],
        local_y: Optional[float],
        goal_local_x: Optional[float],
        goal_local_y: Optional[float],
        current_yaw: Optional[float],
        target_heading: Optional[float],
        distance_m: Optional[float],
        heading_error: Optional[float],
        cmd_lin: float,
        cmd_ang: float,
        coasting_on_imu: bool = False,
        gps_dropout_sec: float = 0.0,
    ) -> None:
        stamp = self.get_clock().now().to_msg()

        state_msg = String()
        state_msg.data = state.value
        self.state_pub.publish(state_msg)

        if distance_m is not None:
            d_msg = Float64()
            d_msg.data = float(distance_m)
            self.dist_pub.publish(d_msg)

        if heading_error is not None:
            h_msg = Float64()
            h_msg.data = float(heading_error)
            self.heading_err_pub.publish(h_msg)

        if local_x is not None and local_y is not None:
            pose_msg = PoseStamped()
            pose_msg.header.stamp = stamp
            pose_msg.header.frame_id = self.frame_id
            pose_msg.pose.position.x = local_x
            pose_msg.pose.position.y = local_y
            yaw = current_yaw if current_yaw is not None else 0.0
            pose_msg.pose.orientation.z = math.sin(0.5 * yaw)
            pose_msg.pose.orientation.w = math.cos(0.5 * yaw)
            self.current_pose_pub.publish(pose_msg)

        if goal_local_x is not None and goal_local_y is not None:
            goal_msg = PoseStamped()
            goal_msg.header.stamp = stamp
            goal_msg.header.frame_id = self.frame_id
            goal_msg.pose.position.x = goal_local_x
            goal_msg.pose.position.y = goal_local_y
            goal_msg.pose.orientation.w = 1.0
            self.goal_pose_pub.publish(goal_msg)

        # Publish straight-line reference path from start -> goal for RViz
        start_xy = self._start_local_xy
        if start_xy is not None and goal_local_x is not None and goal_local_y is not None:
            path_msg = Path()
            path_msg.header.stamp = stamp
            path_msg.header.frame_id = self.frame_id
            sx, sy = start_xy
            yaw_path = math.atan2(goal_local_y - sy, goal_local_x - sx)
            qz = math.sin(0.5 * yaw_path)
            qw = math.cos(0.5 * yaw_path)
            steps = 20
            for i in range(steps + 1):
                t = i / float(steps)
                ps = PoseStamped()
                ps.header.stamp = stamp
                ps.header.frame_id = self.frame_id
                ps.pose.position.x = sx + t * (goal_local_x - sx)
                ps.pose.position.y = sy + t * (goal_local_y - sy)
                ps.pose.orientation.z = qz
                ps.pose.orientation.w = qw
                path_msg.poses.append(ps)
            self.path_pub.publish(path_msg)

        self._publish_markers(
            stamp=stamp,
            state=state,
            local_x=local_x,
            local_y=local_y,
            goal_local_x=goal_local_x,
            goal_local_y=goal_local_y,
            current_yaw=current_yaw,
            distance_m=distance_m,
        )

        gps = self.loc_monitor.latest_gps
        status_payload = {
            'timestamp': now,
            'state': state.value,
            'reason': self.fsm.last_reason,
            'dry_run': self.dry_run,
            'armed': self.safety.armed,
            'estop': self.safety.estop_active,
            'gps_valid': health.gps_valid,
            'gps_quality': health.gps_quality_label,
            'gps_cov_m2': None if not math.isfinite(health.horizontal_cov_m2) else round(health.horizontal_cov_m2, 5),
            'satellites': self.loc_monitor.latest_satellites,
            'imu_valid': health.imu_valid,
            'lat': None if gps is None else gps.latitude,
            'lon': None if gps is None else gps.longitude,
            'local_x': local_x,
            'local_y': local_y,
            'goal_lat': self._goal_lat,
            'goal_lon': self._goal_lon,
            'yaw_enu_deg': None if current_yaw is None else round(math.degrees(current_yaw), 2),
            'compass_deg': None if current_yaw is None else round(enu_yaw_to_compass_deg(current_yaw), 2),
            'target_enu_deg': None if target_heading is None else round(math.degrees(target_heading), 2),
            'heading_error_deg': None if heading_error is None else round(math.degrees(heading_error), 2),
            'distance_m': None if distance_m is None else round(distance_m, 4),
            'goal_tolerance_m': self.fsm.params.goal_tolerance,
            'cmd_linear_x': round(cmd_lin, 4),
            'cmd_angular_z': round(cmd_ang, 4),
            'coasting_on_imu': coasting_on_imu,
            'gps_dropout_sec': round(gps_dropout_sec, 2),
            'failure_reason': health.failure_reason,
        }
        status_msg = String()
        status_msg.data = json.dumps(status_payload)
        self.status_pub.publish(status_msg)

    def _publish_markers(
        self,
        stamp,
        state: NavState,
        local_x: Optional[float],
        local_y: Optional[float],
        goal_local_x: Optional[float],
        goal_local_y: Optional[float],
        current_yaw: Optional[float],
        distance_m: Optional[float],
    ) -> None:
        arr = MarkerArray()

        # 1. Rover trail
        if len(self._trail_points) >= 2:
            trail = Marker()
            trail.header.stamp = stamp
            trail.header.frame_id = self.frame_id
            trail.ns = 'rover_trail'
            trail.id = 0
            trail.type = Marker.LINE_STRIP
            trail.action = Marker.ADD
            trail.scale.x = 0.05
            trail.color.b = 1.0
            trail.color.a = 0.8
            trail.points = [Point(x=px, y=py, z=0.05) for px, py in self._trail_points]
            arr.markers.append(trail)

        # 2. Rover heading arrow
        if local_x is not None and local_y is not None and current_yaw is not None:
            arrow = Marker()
            arrow.header.stamp = stamp
            arrow.header.frame_id = self.frame_id
            arrow.ns = 'rover_heading'
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = local_x
            arrow.pose.position.y = local_y
            arrow.pose.position.z = 0.25
            arrow.pose.orientation.z = math.sin(0.5 * current_yaw)
            arrow.pose.orientation.w = math.cos(0.5 * current_yaw)
            arrow.scale.x = 0.8
            arrow.scale.y = 0.12
            arrow.scale.z = 0.12
            arrow.color.g = 1.0
            arrow.color.a = 0.95
            arr.markers.append(arrow)

        # 3. Goal marker, tolerance ring, line, and distance text
        if goal_local_x is not None and goal_local_y is not None:
            goal_sphere = Marker()
            goal_sphere.header.stamp = stamp
            goal_sphere.header.frame_id = self.frame_id
            goal_sphere.ns = 'goal_marker'
            goal_sphere.id = 2
            goal_sphere.type = Marker.SPHERE
            goal_sphere.action = Marker.ADD
            goal_sphere.pose.position.x = goal_local_x
            goal_sphere.pose.position.y = goal_local_y
            goal_sphere.pose.position.z = 0.2
            goal_sphere.scale.x = 0.25
            goal_sphere.scale.y = 0.25
            goal_sphere.scale.z = 0.25
            goal_sphere.color.r = 0.0 if state == NavState.GOAL_REACHED else 1.0
            goal_sphere.color.g = 1.0 if state == NavState.GOAL_REACHED else 0.2
            goal_sphere.color.a = 0.95
            arr.markers.append(goal_sphere)

            # Tolerance circle
            ring = Marker()
            ring.header.stamp = stamp
            ring.header.frame_id = self.frame_id
            ring.ns = 'goal_tolerance'
            ring.id = 3
            ring.type = Marker.LINE_STRIP
            ring.action = Marker.ADD
            ring.scale.x = 0.04
            ring.color.g = 1.0
            ring.color.a = 0.85
            tol = self.fsm.params.goal_tolerance
            for i in range(37):
                ang = (2.0 * math.pi * i) / 36.0
                ring.points.append(
                    Point(
                        x=goal_local_x + tol * math.cos(ang),
                        y=goal_local_y + tol * math.sin(ang),
                        z=0.05,
                    )
                )
            arr.markers.append(ring)

            if local_x is not None and local_y is not None:
                line = Marker()
                line.header.stamp = stamp
                line.header.frame_id = self.frame_id
                line.ns = 'goal_line'
                line.id = 4
                line.type = Marker.LINE_LIST
                line.action = Marker.ADD
                line.scale.x = 0.05
                line.color.r = 1.0
                line.color.g = 0.85
                line.color.a = 0.9
                line.points = [
                    Point(x=local_x, y=local_y, z=0.1),
                    Point(x=goal_local_x, y=goal_local_y, z=0.1),
                ]
                arr.markers.append(line)

            txt = Marker()
            txt.header.stamp = stamp
            txt.header.frame_id = self.frame_id
            txt.ns = 'status_text'
            txt.id = 5
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = goal_local_x
            txt.pose.position.y = goal_local_y
            txt.pose.position.z = 0.8
            txt.scale.z = 0.35
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            d_txt = f'{distance_m:.2f} m' if distance_m is not None else 'N/A'
            txt.text = f'{state.value}\nDist: {d_txt}'
            arr.markers.append(txt)

        self.markers_pub.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsWaypointNavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero_cmd()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
