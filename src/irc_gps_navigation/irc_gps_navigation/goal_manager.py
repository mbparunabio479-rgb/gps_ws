"""Interactive terminal interface for QBotix Ares GPS waypoint goal management."""

import json
import threading
import time
from typing import Any, Dict, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from irc_gps_navigation.coordinate_converter import CoordinateConverter, validate_lat_lon


class GoalManagerNode(Node):
    """Subscribes to /navigation/status and drives goal input & arming commands."""

    def __init__(self) -> None:
        super().__init__('goal_manager')
        self._lock = threading.Lock()
        self._latest_status: Optional[Dict[str, Any]] = None
        self._last_state: Optional[str] = None

        self.goal_pub = self.create_publisher(NavSatFix, '/gps/set_goal', 10)
        self.cmd_pub = self.create_publisher(String, '/navigation/command', 10)
        self.create_subscription(String, '/navigation/status', self._on_status, 10)

        self.start_cli = self.create_client(Trigger, '/navigation_controller/start')
        self.stop_cli = self.create_client(Trigger, '/navigation_controller/stop')
        self.cancel_cli = self.create_client(Trigger, '/navigation_controller/cancel')
        self.estop_cli = self.create_client(Trigger, '/navigation_controller/estop')
        self.reset_cli = self.create_client(Trigger, '/navigation_controller/reset_estop')

    def _on_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._latest_status = data
            new_state = data.get('state')
            if new_state != self._last_state:
                old_state = self._last_state
                self._last_state = new_state
                if old_state is not None:
                    reason = data.get('failure_reason') or data.get('reason') or ''
                    extra = f' ({reason})' if reason else ''
                    print(f'\n[NAV] {old_state} -> {new_state}{extra}')
                    if new_state in ('SENSOR_FAILURE', 'EMERGENCY_STOP'):
                        print("[ALERT] Rover halted. Resolve sensor issue and type 'reset' before restarting.")

    def get_status(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return dict(self._latest_status) if self._latest_status is not None else None

    def call_trigger(self, client, fallback_cmd: str, timeout_sec: float = 2.0) -> str:
        if client.wait_for_service(timeout_sec=0.5):
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + timeout_sec
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if future.done() and future.result() is not None:
                res = future.result()
                prefix = 'OK' if res.success else 'REJECTED'
                return f'{prefix}: {res.message}'
        # Fallback over topic if service wasn't ready
        msg = String()
        msg.data = fallback_cmd
        self.cmd_pub.publish(msg)
        return f'Sent command: {fallback_cmd}'

    def send_goal(self, lat: float, lon: float) -> None:
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.latitude = lat
        msg.longitude = lon
        self.goal_pub.publish(msg)


def _prompt_float(prompt_text: str, min_val: float, max_val: float) -> Optional[float]:
    while True:
        try:
            raw = input(prompt_text).strip()
        except EOFError:
            return None
        if not raw:
            print('  !! Empty input — please enter a numeric coordinate (or type q to abort).')
            continue
        if raw.lower() in ('q', 'quit', 'cancel'):
            return None
        try:
            val = float(raw)
        except ValueError:
            print('  !! Invalid numeric value — try again.')
            continue
        if not (min_val <= val <= max_val):
            print(f'  !! Value {val} out of range [{min_val}, {max_val}] — try again.')
            continue
        return val


def _print_status_block(st: Optional[Dict[str, Any]]) -> None:
    if st is None:
        print('  [No telemetry from navigation_controller yet]')
        return
    lat = st.get('lat')
    lon = st.get('lon')
    yaw = st.get('yaw_enu_deg')
    comp = st.get('compass_deg')
    dist = st.get('distance_m')
    herr = st.get('heading_error_deg')
    print(f"  State             : {st.get('state')}  (dry_run={st.get('dry_run')}, armed={st.get('armed')})")
    print(f"  GPS Quality       : {st.get('gps_quality')}  | Sats: {st.get('satellites')}  | Valid: {st.get('gps_valid')}")
    print(f"  Current Latitude  : {f'{lat:.8f}' if lat is not None else 'N/A'}")
    print(f"  Current Longitude : {f'{lon:.8f}' if lon is not None else 'N/A'}")
    print(f"  Current Heading   : {f'{yaw:.2f} deg ENU ({comp:.2f} deg Compass)' if yaw is not None else 'N/A'}")
    if dist is not None:
        print(f"  Distance to Goal  : {dist:.3f} m  (tol={st.get('goal_tolerance_m')} m)")
    if herr is not None:
        print(f"  Heading Error     : {herr:.2f} deg")
    print(f"  Commanded Vel     : lin={st.get('cmd_linear_x')} m/s, ang={st.get('cmd_angular_z')} rad/s")
    if st.get('failure_reason'):
        print(f"  Note/Alert        : {st.get('failure_reason')}")


def _interactive_loop(node: GoalManagerNode) -> None:
    converter = CoordinateConverter()

    print()
    print('=' * 52)
    print('                ROVER NAVIGATION')
    print('=' * 52)
    print('Waiting for GPS and Pixhawk...')

    while rclpy.ok():
        st = node.get_status()
        if st is not None and st.get('gps_valid') and st.get('imu_valid'):
            break
        time.sleep(0.25)

    if not rclpy.ok():
        return

    print()
    _print_status_block(node.get_status())
    print()

    while rclpy.ok():
        st = node.get_status()
        if st is not None and st.get('goal_lat') is None:
            print('-' * 52)
            lat = _prompt_float('Enter Goal Latitude  [-80..84]: ', -80.0, 84.0)
            if lat is None:
                break
            lon = _prompt_float('Enter Goal Longitude [-180..180]: ', -180.0, 180.0)
            if lon is None:
                break
            try:
                validate_lat_lon(lat, lon)
            except ValueError as exc:
                print(f'  !! Invalid goal: {exc}\n')
                continue

            node.send_goal(lat, lon)
            time.sleep(0.2)
            st_after = node.get_status()
            print()
            print('Goal received successfully.')
            print(f'Goal Latitude  : {lat:.8f}')
            print(f'Goal Longitude : {lon:.8f}')
            if st_after and st_after.get('lat') is not None and st_after.get('lon') is not None:
                cur_u, goal_u, _ = converter.project_pair_consistent_utm(
                    st_after['lat'], st_after['lon'], lat, lon
                )
                dx, dy, dist = converter.compute_vector_and_distance(
                    cur_u.easting, cur_u.northing, goal_u.easting, goal_u.northing
                )
                print(
                    f'Goal converted to UTM {goal_u.zone_number}{goal_u.zone_letter}: '
                    f'dx={dx:.2f} m, dy={dy:.2f} m, distance={dist:.3f} m'
                )
            print('Waiting for autonomous navigation start.')
            print('=' * 52)

        print('\nCommands: [start] arm & go | [stop] | [cancel] | [estop] | [reset] | [new] | [status] | [quit]')
        try:
            cmd = input('rover> ').strip().lower()
        except EOFError:
            break

        if cmd in ('start', 'arm'):
            confirm = input('Confirm physical area clear and START autonomous drive? (yes/no): ').strip().lower()
            if confirm in ('y', 'yes', 'start'):
                print(' ->', node.call_trigger(node.start_cli, 'START'))
            else:
                print(' -> Start aborted.')
        elif cmd == 'stop':
            print(' ->', node.call_trigger(node.stop_cli, 'STOP'))
        elif cmd == 'cancel':
            print(' ->', node.call_trigger(node.cancel_cli, 'CANCEL'))
        elif cmd in ('estop', 'e', 'kill'):
            print(' ->', node.call_trigger(node.estop_cli, 'ESTOP'))
        elif cmd == 'reset':
            print(' ->', node.call_trigger(node.reset_cli, 'RESET'))
        elif cmd in ('new', 'goal'):
            node.call_trigger(node.cancel_cli, 'CANCEL')
            time.sleep(0.2)
        elif cmd in ('status', 's', ''):
            _print_status_block(node.get_status())
        elif cmd in ('quit', 'q', 'exit'):
            node.call_trigger(node.stop_cli, 'STOP')
            break
        else:
            print('Unknown command.')


def _spin_worker(node: GoalManagerNode) -> None:
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GoalManagerNode()
    spin_thread = threading.Thread(target=_spin_worker, args=(node,), daemon=True)
    spin_thread.start()
    try:
        _interactive_loop(node)
    except KeyboardInterrupt:
        try:
            node.call_trigger(node.stop_cli, 'STOP')
        except Exception:
            pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
