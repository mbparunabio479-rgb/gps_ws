"""Phase 2 Pixhawk Cube Orange+ heading verification & yaw offset calibration tool."""

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from irc_gps_navigation.heading_controller import (
    enu_yaw_to_compass_deg,
    quaternion_to_euler,
    wrap_to_pi,
)


class HeadingCalibratorNode(Node):
    """Prints live Pixhawk ENU roll/pitch/yaw and verifies rotation direction."""

    def __init__(self) -> None:
        super().__init__('heading_calibrator')
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('magnetic_declination_deg', 0.0)

        self.yaw_offset_deg = float(self.get_parameter('yaw_offset_deg').value)
        self.mag_dec_deg = float(self.get_parameter('magnetic_declination_deg').value)
        self._last_raw_yaw: Optional[float] = None

        self.create_subscription(Imu, '/mavros/imu/data', self._on_imu, qos_profile_sensor_data)
        self.get_logger().info(
            'Listening to /mavros/imu/data...\n'
            'Verify ROS ENU convention:\n'
            '  Rover facing EAST  -> ENU Yaw ~   0.0 deg (Compass  90 deg)\n'
            '  Rover facing NORTH -> ENU Yaw ~ +90.0 deg (Compass   0 deg)\n'
            '  Rover facing WEST  -> ENU Yaw ~ +-180 deg (Compass 270 deg)\n'
            '  Rover facing SOUTH -> ENU Yaw ~ -90.0 deg (Compass 180 deg)\n'
            'Rotate rover CCW (left): Yaw MUST increase and gyro Z must be positive (+).'
        )

    def _on_imu(self, msg: Imu) -> None:
        try:
            roll, pitch, raw_yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
            )
        except ValueError:
            return

        corr_yaw = wrap_to_pi(
            raw_yaw + math.radians(self.yaw_offset_deg + self.mag_dec_deg)
        )
        raw_deg = math.degrees(raw_yaw)
        corr_deg = math.degrees(corr_yaw)
        compass_deg = enu_yaw_to_compass_deg(corr_yaw)

        # Suggested yaw_offset if rover is currently pointed due EAST (0 deg ENU)
        east_offset = math.degrees(wrap_to_pi(-raw_yaw))
        # Suggested yaw_offset if rover is currently pointed due NORTH (+90 deg ENU)
        north_offset = math.degrees(wrap_to_pi(math.pi / 2.0 - raw_yaw))

        self.get_logger().info(
            f'Raw ENU={raw_deg:7.2f} deg | Corrected ENU={corr_deg:7.2f} deg '
            f'| Compass={compass_deg:6.2f} deg | GyroZ={msg.angular_velocity.z:+6.3f} rad/s '
            f'| Roll={math.degrees(roll):+5.1f} Pitch={math.degrees(pitch):+5.1f} '
            f'| [If facing EAST: yaw_offset={east_offset:+.2f} | If NORTH: {north_offset:+.2f}]',
            throttle_duration_sec=0.5,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeadingCalibratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
