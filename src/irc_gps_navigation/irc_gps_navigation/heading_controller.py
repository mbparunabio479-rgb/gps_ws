"""ROS ENU heading estimation, angle wrapping, and angular proportional controller."""

from dataclasses import dataclass
import math
from typing import Tuple


def wrap_to_pi(angle_rad: float) -> float:
    """Wrap an angle in radians into [-pi, +pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def quaternion_to_euler(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to intrinsic ZYX / extrinsic XYZ (roll, pitch, yaw) rad.

    Returns (roll, pitch, yaw) following ROS REP-103 conventions.
    Raises ValueError if quaternion has non-finite values or zero norm.
    """
    if not all(math.isfinite(v) for v in (x, y, z, w)):
        raise ValueError('Quaternion contains non-finite values')

    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        raise ValueError('Quaternion has near-zero norm')

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    # Roll (X-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (Y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    # Yaw (Z-axis rotation, ENU: 0=East, +pi/2=North)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def enu_yaw_to_compass_deg(yaw_enu_rad: float) -> float:
    """Convert ROS ENU yaw (0=East, +90 deg=North) to compass bearing (0=N, 90=E, [0, 360))."""
    return (90.0 - math.degrees(yaw_enu_rad)) % 360.0


@dataclass
class HeadingParams:
    """Configuration parameters for heading estimation and angular control."""

    yaw_offset_rad: float = 0.0
    magnetic_declination_rad: float = 0.0
    heading_kp: float = 0.8
    max_angular_speed: float = 0.30
    min_effective_angular_speed: float = 0.12
    angular_deadband_deg: float = 1.5
    heading_tolerance_deg: float = 5.0
    realign_threshold_deg: float = 20.0
    max_angular_accel: float = 0.8

    @property
    def angular_deadband_rad(self) -> float:
        return math.radians(self.angular_deadband_deg)

    @property
    def heading_tolerance_rad(self) -> float:
        return math.radians(self.heading_tolerance_deg)

    @property
    def realign_threshold_rad(self) -> float:
        return math.radians(self.realign_threshold_deg)


class HeadingController:
    """Computes ENU yaw, target bearing, heading error, and angular velocity commands."""

    def __init__(self, params: HeadingParams) -> None:
        self.params = params
        self._last_angular_cmd: float = 0.0

    def reset(self) -> None:
        self._last_angular_cmd = 0.0

    def process_imu_yaw(self, raw_enu_yaw_rad: float) -> float:
        """Apply mounting yaw offset and magnetic declination in ENU [-pi, +pi]."""
        corrected = (
            raw_enu_yaw_rad
            + self.params.yaw_offset_rad
            + self.params.magnetic_declination_rad
        )
        return wrap_to_pi(corrected)

    @staticmethod
    def compute_target_heading(dx: float, dy: float) -> float:
        """Compute target ENU heading in radians (0=East, +pi/2=North) from (dx, dy)."""
        return math.atan2(dy, dx)

    @staticmethod
    def compute_heading_error(target_yaw_rad: float, current_yaw_rad: float) -> float:
        """Compute shortest signed angular error in [-pi, +pi].

        Positive error means target is CCW (to the left) of current heading (+angular.z).
        Negative error means target is CW (to the right) of current heading (-angular.z).
        """
        return wrap_to_pi(target_yaw_rad - current_yaw_rad)

    def is_aligned(self, heading_error_rad: float) -> bool:
        return abs(heading_error_rad) <= self.params.heading_tolerance_rad

    def needs_realignment(self, heading_error_rad: float) -> bool:
        return abs(heading_error_rad) > self.params.realign_threshold_rad

    def compute_angular_command(
        self,
        heading_error_rad: float,
        dt: float,
        is_aligning: bool,
    ) -> float:
        """Compute bounded, slew-limited angular.z command (rad/s)."""
        if abs(heading_error_rad) <= self.params.angular_deadband_rad:
            raw_cmd = 0.0
        elif is_aligning and self.is_aligned(heading_error_rad):
            raw_cmd = 0.0
        else:
            raw_cmd = self.params.heading_kp * heading_error_rad
            if is_aligning and abs(raw_cmd) < self.params.min_effective_angular_speed:
                raw_cmd = math.copysign(
                    self.params.min_effective_angular_speed, heading_error_rad
                )
            raw_cmd = max(
                -self.params.max_angular_speed,
                min(self.params.max_angular_speed, raw_cmd),
            )

        if dt > 0.0 and self.params.max_angular_accel > 0.0:
            max_delta = self.params.max_angular_accel * dt
            delta = raw_cmd - self._last_angular_cmd
            if abs(delta) > max_delta:
                raw_cmd = self._last_angular_cmd + math.copysign(max_delta, delta)

        self._last_angular_cmd = raw_cmd
        return raw_cmd
