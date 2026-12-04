import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped

import utm
import math
import threading
import matplotlib
matplotlib.use('TkAgg')           # works on desktop; change to 'Qt5Agg' if needed
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from collections import deque


# ---------------------------------------------------------------------------
# Helper — prompt for goal lat/lon on the terminal before ROS spin starts
# ---------------------------------------------------------------------------

def prompt_goal():
    print()
    print('=' * 55)
    print('   IRC ROVER  —  GPS NAVIGATION GOAL SETUP')
    print('=' * 55)
    while True:
        try:
            raw = input('  Enter GOAL  Latitude  (decimal degrees): ').strip()
            goal_lat = float(raw)
            raw = input('  Enter GOAL  Longitude (decimal degrees): ').strip()
            goal_lon = float(raw)

            raw = input(
                '  Goal tolerance in metres          [default 1.5]: '
            ).strip()
            goal_tol = float(raw) if raw else 1.5

            print()
            print(f'  Goal set → Lat: {goal_lat:.8f}  Lon: {goal_lon:.8f}')
            print(f'  Tolerance      : {goal_tol:.1f} m')
            print('=' * 55)
            print()
            return goal_lat, goal_lon, goal_tol

        except ValueError:
            print('  !! Invalid input — please enter numeric values.\n')


# ---------------------------------------------------------------------------
# Live matplotlib dashboard
#   subplot 1 (top)    — distance to goal over time
#   subplot 2 (bottom) — 2-D path  (rover track + goal marker)
# ---------------------------------------------------------------------------

class LiveGraph:

    MAX_POINTS = 500          # ring buffer depth

    def __init__(self, goal_x: float, goal_y: float, tolerance: float):
        self._goal_x = goal_x
        self._goal_y = goal_y
        self._tol = tolerance
        self._lock = threading.Lock()

        # ring buffers
        self._times = deque(maxlen=self.MAX_POINTS)   # seconds elapsed
        self._dists = deque(maxlen=self.MAX_POINTS)   # metres to goal
        self._xs    = deque(maxlen=self.MAX_POINTS)   # rover local X
        self._ys    = deque(maxlen=self.MAX_POINTS)   # rover local Y

        self._t0 = None           # first timestamp (seconds)
        self._goal_reached = False

        plt.ion()
        self._fig = plt.figure(figsize=(10, 8))
        self._fig.canvas.manager.set_window_title('IRC Rover — GPS Navigation')
        gs = gridspec.GridSpec(2, 1, figure=self._fig, hspace=0.4)

        # --- Distance subplot ---
        self._ax_dist = self._fig.add_subplot(gs[0])
        self._ax_dist.set_title('Distance to Goal  (metres)', fontsize=12, fontweight='bold')
        self._ax_dist.set_xlabel('Time (s)')
        self._ax_dist.set_ylabel('Distance (m)')
        self._ax_dist.grid(True, linestyle='--', alpha=0.5)
        self._line_dist, = self._ax_dist.plot([], [], 'b-', linewidth=1.5)
        self._line_tol  = self._ax_dist.axhline(
            y=tolerance, color='g', linestyle='--',
            linewidth=1.2, label=f'Tolerance ({tolerance:.1f} m)'
        )
        self._ax_dist.legend(loc='upper right', fontsize=8)
        self._txt_dist = self._ax_dist.text(
            0.02, 0.92, '', transform=self._ax_dist.transAxes,
            fontsize=10, color='navy',
            bbox=dict(boxstyle='round,pad=0.3', facecolor='lightyellow', alpha=0.8)
        )

        # --- 2-D path subplot ---
        self._ax_path = self._fig.add_subplot(gs[1])
        self._ax_path.set_title('2-D Position  (local ENU frame, metres)', fontsize=12, fontweight='bold')
        self._ax_path.set_xlabel('East  X (m)')
        self._ax_path.set_ylabel('North  Y (m)')
        self._ax_path.set_aspect('equal')
        self._ax_path.grid(True, linestyle='--', alpha=0.5)

        # goal marker + tolerance circle
        self._ax_path.plot(goal_x, goal_y, 'r*', markersize=16, label='Goal', zorder=5)
        tol_circle = plt.Circle(
            (goal_x, goal_y), tolerance,
            color='green', fill=False, linestyle='--', linewidth=1.2, label='Tolerance'
        )
        self._ax_path.add_patch(tol_circle)

        self._line_path,  = self._ax_path.plot([], [], 'b-',  linewidth=1.2, alpha=0.7)
        self._point_rover, = self._ax_path.plot([], [], 'bo', markersize=8,  label='Rover')
        self._ax_path.legend(loc='upper right', fontsize=8)

        # "GOAL REACHED" banner (hidden until triggered)
        self._banner = self._ax_path.text(
            0.5, 0.5, '', transform=self._ax_path.transAxes,
            ha='center', va='center', fontsize=20, fontweight='bold',
            color='green',
            bbox=dict(boxstyle='round,pad=0.5', facecolor='lightgreen', alpha=0.85),
            visible=False
        )

        plt.tight_layout()
        plt.pause(0.05)

    # ------------------------------------------------------------------
    # Called from the ROS callback (any thread) to push new data
    # ------------------------------------------------------------------

    def update(self, local_x: float, local_y: float,
               distance: float, goal_reached: bool):
        import time
        t = time.monotonic()
        with self._lock:
            if self._t0 is None:
                self._t0 = t
            self._times.append(t - self._t0)
            self._dists.append(distance)
            self._xs.append(local_x)
            self._ys.append(local_y)
            self._goal_reached = goal_reached

    # ------------------------------------------------------------------
    # Called from the ROS timer callback (main thread) to redraw
    # ------------------------------------------------------------------

    def redraw(self):
        with self._lock:
            if not self._times:
                plt.pause(0.01)
                return
            times  = list(self._times)
            dists  = list(self._dists)
            xs     = list(self._xs)
            ys     = list(self._ys)
            gr     = self._goal_reached

        # distance plot
        self._line_dist.set_data(times, dists)
        self._ax_dist.relim()
        self._ax_dist.autoscale_view()
        cur_dist = dists[-1]
        self._txt_dist.set_text(f'Current distance: {cur_dist:.2f} m')

        # path plot
        self._line_path.set_data(xs, ys)
        self._point_rover.set_data([xs[-1]], [ys[-1]])
        all_x = xs + [self._goal_x]
        all_y = ys + [self._goal_y]
        pad = max(5.0, 0.15 * (max(all_x) - min(all_x) + 1))
        self._ax_path.set_xlim(min(all_x) - pad, max(all_x) + pad)
        self._ax_path.set_ylim(min(all_y) - pad, max(all_y) + pad)

        # goal-reached banner
        self._banner.set_visible(gr)
        if gr:
            self._banner.set_text('★  GOAL REACHED  ★')
            self._ax_dist.set_facecolor('#e8ffe8')
        else:
            self._ax_dist.set_facecolor('white')

        self._fig.canvas.draw_idle()
        plt.pause(0.01)


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------

class GPSNavigation(Node):

    def __init__(self, goal_latitude, goal_longitude, goal_tolerance):
        super().__init__('gps_navigation')

        # ------------------------------------------------
        # Goal (passed in from terminal prompt)
        # ------------------------------------------------

        self.goal_latitude  = goal_latitude
        self.goal_longitude = goal_longitude
        self.goal_tolerance = goal_tolerance

        (
            self.goal_easting,
            self.goal_northing,
            self.goal_zone,
            self.goal_letter
        ) = utm.from_latlon(self.goal_latitude, self.goal_longitude)

        self.get_logger().info('========== GPS NAVIGATION ==========')
        self.get_logger().info(f'Goal Lat      : {self.goal_latitude:.8f}')
        self.get_logger().info(f'Goal Lon      : {self.goal_longitude:.8f}')
        self.get_logger().info(f'Goal UTM Zone : {self.goal_zone}{self.goal_letter}')
        self.get_logger().info(f'Goal Easting  : {self.goal_easting:.3f} m')
        self.get_logger().info(f'Goal Northing : {self.goal_northing:.3f} m')
        self.get_logger().info(f'Goal tolerance: {self.goal_tolerance:.1f} m')
        self.get_logger().info('=====================================')

        # ------------------------------------------------
        # State
        # ------------------------------------------------

        self.current_easting  = None
        self.current_northing = None
        self.current_zone     = None
        self.current_letter   = None
        self.origin_easting   = None
        self.origin_northing  = None
        self.goal_reached     = False

        # ------------------------------------------------
        # Publishers
        # ------------------------------------------------

        self.pose_pub = self.create_publisher(PoseStamped, '/gps/pose',      10)
        self.goal_pose_pub = self.create_publisher(PoseStamped, '/gps/goal_pose', 10)

        # ------------------------------------------------
        # Live graph
        # Goal local X/Y is (0, 0) relative to origin, so use
        # (goal_easting - origin, goal_northing - origin).
        # We don't know origin yet, so set goal marker at (0,0)
        # for now; it will be correct once origin is fixed.
        # Initialise with a placeholder; the graph updates live.
        # ------------------------------------------------

        self._graph = None          # created after first fix

        # ------------------------------------------------
        # Subscriber
        # ------------------------------------------------

        self.subscription = self.create_subscription(
            NavSatFix, '/fix', self.gps_callback, 10
        )

        # ------------------------------------------------
        # Timer — redraws the matplotlib graph at ~10 Hz
        # Must run in the same thread as spin (main thread)
        # ------------------------------------------------

        self._redraw_timer = self.create_timer(0.1, self._redraw_callback)

        self.get_logger().info('Waiting for Reach M2 GPS data on /fix ...')

    # ------------------------------------------------------------------

    def _redraw_callback(self):
        if self._graph is not None:
            self._graph.redraw()

    # ------------------------------------------------------------------

    def gps_callback(self, msg: NavSatFix):

        if msg.status.status < 0:
            self.get_logger().warn('GPS fix invalid — skipping', throttle_duration_sec=5.0)
            return

        current_latitude  = msg.latitude
        current_longitude = msg.longitude

        # WGS84 → UTM
        (
            self.current_easting,
            self.current_northing,
            self.current_zone,
            self.current_letter
        ) = utm.from_latlon(current_latitude, current_longitude)

        # UTM zone sanity check
        if self.current_zone != self.goal_zone:
            self.get_logger().error(
                'Current GPS and goal are in different UTM zones!',
                throttle_duration_sec=10.0
            )
            return

        # ------------------------------------------------
        # Fix local Cartesian origin once at first valid fix
        # X = easting  - origin_easting
        # Y = northing - origin_northing
        # ------------------------------------------------

        if self.origin_easting is None:
            self.origin_easting  = self.current_easting
            self.origin_northing = self.current_northing
            self.get_logger().info(
                f'Local origin fixed: '
                f'E={self.origin_easting:.3f} m  '
                f'N={self.origin_northing:.3f} m'
            )

            # Now we know origin → compute goal in local frame and init graph
            goal_x = self.goal_easting  - self.origin_easting
            goal_y = self.goal_northing - self.origin_northing
            self._graph = LiveGraph(goal_x, goal_y, self.goal_tolerance)

        local_x = self.current_easting  - self.origin_easting
        local_y = self.current_northing - self.origin_northing

        goal_x  = self.goal_easting  - self.origin_easting
        goal_y  = self.goal_northing - self.origin_northing

        # ------------------------------------------------
        # Distance to goal
        # ------------------------------------------------

        distance = math.sqrt(
            (self.goal_easting  - self.current_easting)  ** 2 +
            (self.goal_northing - self.current_northing) ** 2
        )

        # ------------------------------------------------
        # Goal detection
        # ------------------------------------------------

        if distance <= self.goal_tolerance:
            if not self.goal_reached:
                self.goal_reached = True
                self.get_logger().info('*' * 44)
                self.get_logger().info('*          ★  GOAL REACHED!  ★            *')
                self.get_logger().info(f'*   Distance = {distance:.3f} m                    *')
                self.get_logger().info('*' * 44)
        else:
            self.goal_reached = False

        # ------------------------------------------------
        # Push data to live graph
        # ------------------------------------------------

        if self._graph is not None:
            self._graph.update(local_x, local_y, distance, self.goal_reached)

        # ------------------------------------------------
        # Publish poses
        # ------------------------------------------------

        now = self.get_clock().now().to_msg()

        pose_msg = PoseStamped()
        pose_msg.header.stamp    = now
        pose_msg.header.frame_id = 'odom'
        pose_msg.pose.position.x = local_x
        pose_msg.pose.position.y = local_y
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.w = 1.0
        self.pose_pub.publish(pose_msg)

        goal_pose_msg = PoseStamped()
        goal_pose_msg.header.stamp    = now
        goal_pose_msg.header.frame_id = 'odom'
        goal_pose_msg.pose.position.x = goal_x
        goal_pose_msg.pose.position.y = goal_y
        goal_pose_msg.pose.position.z = 0.0
        goal_pose_msg.pose.orientation.w = 1.0
        self.goal_pose_pub.publish(goal_pose_msg)

        # ------------------------------------------------
        # Terminal log (throttled to avoid flood)
        # ------------------------------------------------

        self.get_logger().info(
            f'Lat={current_latitude:.7f}  Lon={current_longitude:.7f}  '
            f'| X={local_x:.2f} m  Y={local_y:.2f} m  '
            f'| Dist={distance:.2f} m'
            + ('  ★ GOAL REACHED' if self.goal_reached else ''),
            throttle_duration_sec=1.0
        )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):

    # Prompt for goal BEFORE initialising ROS so the terminal is clean
    goal_lat, goal_lon, goal_tol = prompt_goal()

    rclpy.init(args=args)
    node = GPSNavigation(goal_lat, goal_lon, goal_tol)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()
    plt.close('all')


if __name__ == '__main__':
    main()
