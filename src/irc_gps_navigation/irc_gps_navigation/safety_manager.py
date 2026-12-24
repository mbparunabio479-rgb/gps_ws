"""Hardware safety gate, velocity clamping, acceleration limiting, and E-stop manager."""

from dataclasses import dataclass
import math
from typing import Tuple

from irc_gps_navigation.localization_monitor import LocalizationHealth


@dataclass
class SafetyParams:
    """Velocity limits, acceleration ramps, and watchdog parameters."""

    max_linear_speed: float = 0.30
    max_angular_speed: float = 0.30
    max_linear_accel: float = 0.40
    max_linear_decel: float = 0.80
    max_angular_accel: float = 0.80
    require_esp32_heartbeat: bool = True
    esp32_heartbeat_timeout: float = 1.0


class SafetyManager:
    """Enforces E-stop latching, sensor/motor link interlocks, and smooth velocity limits."""

    def __init__(self, params: SafetyParams) -> None:
        self.params = params
        self._estop_active: bool = False
        self._estop_reason: str = ''
        self._armed: bool = False
        self._esp32_connected: bool = False
        self._last_esp32_heartbeat_sec: float = -1.0
        self._last_linear_cmd: float = 0.0
        self._last_angular_cmd: float = 0.0

    @property
    def estop_active(self) -> bool:
        return self._estop_active

    @property
    def estop_reason(self) -> str:
        return self._estop_reason

    @property
    def armed(self) -> bool:
        return self._armed

    def trigger_estop(self, reason: str) -> None:
        self._estop_active = True
        self._estop_reason = reason
        self._armed = False
        self._last_linear_cmd = 0.0
        self._last_angular_cmd = 0.0

    def reset_estop(self) -> bool:
        """Explicit user recovery from E-stop; leaves rover disarmed until re-armed."""
        self._estop_active = False
        self._estop_reason = ''
        self._armed = False
        self._last_linear_cmd = 0.0
        self._last_angular_cmd = 0.0
        return True

    def arm(self) -> bool:
        if self._estop_active:
            return False
        self._armed = True
        return True

    def disarm(self) -> None:
        self._armed = False
        self._last_linear_cmd = 0.0
        self._last_angular_cmd = 0.0

    def update_esp32_status(self, connected: bool, now_sec: float) -> None:
        self._esp32_connected = connected
        if connected:
            self._last_esp32_heartbeat_sec = now_sec

    def is_esp32_healthy(self, now_sec: float, dry_run: bool) -> Tuple[bool, str]:
        if dry_run or not self.params.require_esp32_heartbeat:
            return True, ''
        if not self._esp32_connected:
            return False, 'ESP32 motor bridge disconnected'
        if self._last_esp32_heartbeat_sec < 0.0:
            return False, 'ESP32 heartbeat not received'
        age = now_sec - self._last_esp32_heartbeat_sec
        if age > self.params.esp32_heartbeat_timeout:
            return False, f'ESP32 heartbeat stale ({age:.2f}s)'
        return True, ''

    def check_motion_allowed(
        self,
        health: LocalizationHealth,
        now_sec: float,
        dry_run: bool,
        allow_gps_coast: bool = False,
    ) -> Tuple[bool, str]:
        """Return (allowed, reason). Never permits motion unless every safety gate passes.

        When allow_gps_coast is True (bounded transient GPS dropout grace window),
        GPS validity/quality checks are relaxed, while E-STOP, armed state,
        Pixhawk IMU validity, and ESP32 link checks remain strictly enforced.
        """
        if self._estop_active:
            return False, f'EMERGENCY_STOP: {self._estop_reason}'
        if not self._armed:
            return False, 'Rover not armed'
        if not health.imu_valid:
            return False, f'Pixhawk IMU failure: {health.failure_reason}'
        if not allow_gps_coast:
            if not health.gps_valid:
                return False, f'GPS failure: {health.failure_reason}'
            if not health.gps_quality_ok:
                return False, f'GPS quality insufficient: {health.failure_reason}'
        esp_ok, esp_reason = self.is_esp32_healthy(now_sec, dry_run)
        if not esp_ok:
            return False, esp_reason
        return True, ''

    def filter_command(
        self,
        desired_linear: float,
        desired_angular: float,
        dt: float,
        allow_motion: bool,
    ) -> Tuple[float, float]:
        """Apply immediate safety zeroing, clamping, and acceleration rate limits."""
        if not allow_motion:
            self._last_linear_cmd = 0.0
            self._last_angular_cmd = 0.0
            return 0.0, 0.0

        if not (math.isfinite(desired_linear) and math.isfinite(desired_angular)):
            self._last_linear_cmd = 0.0
            self._last_angular_cmd = 0.0
            return 0.0, 0.0

        # Never command negative reverse velocity in Stage 1 point-to-point forward nav
        lin = max(0.0, min(self.params.max_linear_speed, desired_linear))
        ang = max(
            -self.params.max_angular_speed,
            min(self.params.max_angular_speed, desired_angular),
        )

        if dt > 0.0:
            # Linear accel/decel ramp
            lin_diff = lin - self._last_linear_cmd
            if lin_diff > 0.0:
                max_up = self.params.max_linear_accel * dt
                if lin_diff > max_up:
                    lin = self._last_linear_cmd + max_up
            elif lin_diff < 0.0:
                max_down = self.params.max_linear_decel * dt
                if -lin_diff > max_down:
                    lin = self._last_linear_cmd - max_down

            # Angular accel ramp
            ang_diff = ang - self._last_angular_cmd
            max_ang_step = self.params.max_angular_accel * dt
            if abs(ang_diff) > max_ang_step:
                ang = self._last_angular_cmd + math.copysign(max_ang_step, ang_diff)

        self._last_linear_cmd = lin
        self._last_angular_cmd = ang
        return lin, ang
