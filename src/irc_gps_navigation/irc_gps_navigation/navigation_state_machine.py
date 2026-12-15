"""Explicit 12-state finite state machine for Stage 1 GPS + Pixhawk navigation."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Callable, Optional


class NavState(str, Enum):
    """Required navigation states."""

    WAITING_FOR_SENSORS = 'WAITING_FOR_SENSORS'
    WAITING_FOR_GPS_QUALITY = 'WAITING_FOR_GPS_QUALITY'
    GOAL_RECEIVED = 'GOAL_RECEIVED'
    READY_TO_START = 'READY_TO_START'
    ALIGNING_TO_GOAL = 'ALIGNING_TO_GOAL'
    MOVING_TO_GOAL = 'MOVING_TO_GOAL'
    FINAL_APPROACH = 'FINAL_APPROACH'
    VERIFYING_GOAL = 'VERIFYING_GOAL'
    GOAL_REACHED = 'GOAL_REACHED'
    STOPPED = 'STOPPED'
    EMERGENCY_STOP = 'EMERGENCY_STOP'
    SENSOR_FAILURE = 'SENSOR_FAILURE'


ACTIVE_MOTION_STATES = {
    NavState.ALIGNING_TO_GOAL,
    NavState.MOVING_TO_GOAL,
    NavState.FINAL_APPROACH,
}

NAVIGATING_STATES = ACTIVE_MOTION_STATES | {NavState.VERIFYING_GOAL}


@dataclass
class StateMachineParams:
    """Thresholds controlling navigation state transitions."""

    goal_tolerance: float = 0.50
    final_approach_distance: float = 2.0
    heading_tolerance_rad: float = math.radians(5.0)
    realign_threshold_rad: float = math.radians(20.0)
    goal_verification_duration: float = 3.0
    max_goal_verify_speed: float = 0.15
    rotation_timeout_sec: float = 30.0


class NavigationStateMachine:
    """Explicit state machine managing transitions, timers, and safety latching."""

    def __init__(
        self,
        params: StateMachineParams,
        log_fn: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.params = params
        self._log_fn = log_fn
        self._state: NavState = NavState.WAITING_FOR_SENSORS
        self._state_entered_at: float = 0.0
        self._verify_started_at: Optional[float] = None
        self._last_verify_elapsed: float = 0.0
        self._goal_set: bool = False
        self._start_requested: bool = False
        self._last_reason: str = 'Initialized'

    @property
    def state(self) -> NavState:
        return self._state

    @property
    def last_reason(self) -> str:
        return self._last_reason

    @property
    def goal_set(self) -> bool:
        return self._goal_set

    @property
    def verification_elapsed(self) -> float:
        return 0.0 if self._verify_started_at is None else self._last_verify_elapsed

    def _transition(self, target: NavState, now_sec: float, reason: str) -> None:
        if target == self._state:
            return
        prev = self._state
        self._state = target
        self._state_entered_at = now_sec
        self._last_reason = reason
        if target != NavState.VERIFYING_GOAL:
            self._verify_started_at = None
        if self._log_fn is not None:
            self._log_fn(f'State transition: {prev.value} -> {target.value} ({reason})')

    def set_goal(self, now_sec: float) -> None:
        self._goal_set = True
        self._start_requested = False
        self._verify_started_at = None
        if self._state not in (NavState.EMERGENCY_STOP, NavState.SENSOR_FAILURE):
            self._transition(NavState.GOAL_RECEIVED, now_sec, 'New goal accepted')

    def request_start(self, now_sec: float) -> bool:
        if self._state == NavState.READY_TO_START and self._goal_set:
            self._start_requested = True
            return True
        return False

    def request_stop(self, now_sec: float, reason: str = 'User stop requested') -> None:
        self._start_requested = False
        self._verify_started_at = None
        if self._state != NavState.EMERGENCY_STOP:
            self._transition(NavState.STOPPED, now_sec, reason)

    def request_cancel(self, now_sec: float) -> None:
        self._goal_set = False
        self._start_requested = False
        self._verify_started_at = None
        if self._state != NavState.EMERGENCY_STOP:
            self._transition(NavState.STOPPED, now_sec, 'Goal cancelled by user')

    def trigger_estop(self, now_sec: float, reason: str) -> None:
        self._start_requested = False
        self._verify_started_at = None
        self._transition(NavState.EMERGENCY_STOP, now_sec, reason)

    def reset_from_estop_or_failure(self, now_sec: float) -> None:
        self._start_requested = False
        self._verify_started_at = None
        self._transition(NavState.STOPPED, now_sec, 'Operator reset acknowledged')

    def step(
        self,
        now_sec: float,
        sensors_available: bool,
        sensors_valid: bool,
        gps_quality_ok: bool,
        esp32_ok: bool,
        distance_m: Optional[float],
        heading_error_rad: Optional[float],
        rover_speed_mps: float,
        failure_reason: str = '',
    ) -> NavState:
        """Advance state machine one control tick."""
        self._last_verify_elapsed = 0.0

        # EMERGENCY_STOP requires explicit operator reset
        if self._state == NavState.EMERGENCY_STOP:
            return self._state

        # SENSOR_FAILURE during active navigation/armed state locks until explicit reset
        if self._state == NavState.SENSOR_FAILURE:
            return self._state

        # Active motion / verification sensor & motor link interlock
        if self._state in NAVIGATING_STATES:
            if not sensors_valid or not gps_quality_ok or not esp32_ok:
                self._start_requested = False
                self._transition(
                    NavState.SENSOR_FAILURE,
                    now_sec,
                    failure_reason or 'Critical sensor/link lost during navigation',
                )
                return self._state

        # Pre-navigation sensor readiness gates
        if not sensors_available or not sensors_valid:
            if self._state in (
                NavState.WAITING_FOR_SENSORS,
                NavState.WAITING_FOR_GPS_QUALITY,
                NavState.GOAL_RECEIVED,
                NavState.READY_TO_START,
            ):
                self._transition(
                    NavState.WAITING_FOR_SENSORS,
                    now_sec,
                    failure_reason or 'Waiting for GPS and Pixhawk IMU',
                )
                return self._state

        if not gps_quality_ok:
            if self._state in (
                NavState.WAITING_FOR_SENSORS,
                NavState.WAITING_FOR_GPS_QUALITY,
                NavState.GOAL_RECEIVED,
                NavState.READY_TO_START,
            ):
                self._transition(
                    NavState.WAITING_FOR_GPS_QUALITY,
                    now_sec,
                    failure_reason or 'Waiting for required GPS RTK quality',
                )
                return self._state

        # Sensors & GPS quality are valid here
        if self._state in (NavState.WAITING_FOR_SENSORS, NavState.WAITING_FOR_GPS_QUALITY):
            if self._goal_set:
                self._transition(NavState.GOAL_RECEIVED, now_sec, 'Sensors valid; goal ready')
            else:
                self._transition(
                    NavState.WAITING_FOR_GPS_QUALITY if not gps_quality_ok else NavState.STOPPED,
                    now_sec,
                    'Sensors ready; awaiting goal entry',
                )
                return self._state

        if self._state == NavState.STOPPED:
            if self._goal_set and sensors_valid and gps_quality_ok:
                self._transition(NavState.READY_TO_START, now_sec, 'Sensors valid; ready to start')
            return self._state

        if self._state == NavState.GOAL_RECEIVED:
            if self._goal_set and sensors_valid and gps_quality_ok:
                self._transition(
                    NavState.READY_TO_START, now_sec, 'Goal validated; awaiting START'
                )
            return self._state

        if self._state == NavState.READY_TO_START:
            if self._start_requested and self._goal_set:
                self._start_requested = False
                if distance_m is not None and distance_m <= self.params.goal_tolerance:
                    self._verify_started_at = now_sec
                    self._transition(
                        NavState.VERIFYING_GOAL,
                        now_sec,
                        f'Already within goal radius ({distance_m:.3f} m)',
                    )
                elif (
                    heading_error_rad is not None
                    and abs(heading_error_rad) <= self.params.heading_tolerance_rad
                ):
                    if distance_m is not None and distance_m <= self.params.final_approach_distance:
                        self._transition(
                            NavState.FINAL_APPROACH, now_sec, 'Aligned; entering final approach'
                        )
                    else:
                        self._transition(
                            NavState.MOVING_TO_GOAL, now_sec, 'Aligned; moving toward goal'
                        )
                else:
                    self._transition(
                        NavState.ALIGNING_TO_GOAL, now_sec, 'Rotating to align with goal'
                    )
            return self._state

        # Active navigation states require valid distance and heading error
        if distance_m is None or heading_error_rad is None:
            self._transition(
                NavState.SENSOR_FAILURE, now_sec, 'Missing distance/heading during navigation'
            )
            return self._state

        if self._state == NavState.ALIGNING_TO_GOAL:
            if distance_m <= self.params.goal_tolerance:
                self._verify_started_at = now_sec
                self._transition(
                    NavState.VERIFYING_GOAL,
                    now_sec,
                    f'Entered goal radius ({distance_m:.3f} m)',
                )
            elif abs(heading_error_rad) <= self.params.heading_tolerance_rad:
                if distance_m <= self.params.final_approach_distance:
                    self._transition(
                        NavState.FINAL_APPROACH, now_sec, 'Aligned; entering final approach'
                    )
                else:
                    self._transition(
                        NavState.MOVING_TO_GOAL, now_sec, 'Aligned; starting forward motion'
                    )
            elif (
                self.params.rotation_timeout_sec > 0.0
                and (now_sec - self._state_entered_at) > self.params.rotation_timeout_sec
            ):
                self._transition(
                    NavState.STOPPED,
                    now_sec,
                    f'Rotation timeout ({self.params.rotation_timeout_sec:.1f}s) exceeded',
                )
            return self._state

        if self._state == NavState.MOVING_TO_GOAL:
            if distance_m <= self.params.goal_tolerance:
                self._verify_started_at = now_sec
                self._transition(
                    NavState.VERIFYING_GOAL,
                    now_sec,
                    f'Entered goal radius ({distance_m:.3f} m)',
                )
            elif abs(heading_error_rad) > self.params.realign_threshold_rad:
                self._transition(
                    NavState.ALIGNING_TO_GOAL,
                    now_sec,
                    f'Heading error {math.degrees(heading_error_rad):.1f} deg exceeded threshold',
                )
            elif distance_m <= self.params.final_approach_distance:
                self._transition(
                    NavState.FINAL_APPROACH,
                    now_sec,
                    f'Within final approach distance ({distance_m:.2f} m)',
                )
            return self._state

        if self._state == NavState.FINAL_APPROACH:
            if distance_m <= self.params.goal_tolerance:
                self._verify_started_at = now_sec
                self._transition(
                    NavState.VERIFYING_GOAL,
                    now_sec,
                    f'Entered goal radius ({distance_m:.3f} m)',
                )
            elif abs(heading_error_rad) > self.params.realign_threshold_rad:
                self._transition(
                    NavState.ALIGNING_TO_GOAL,
                    now_sec,
                    f'Heading drift in final approach ({math.degrees(heading_error_rad):.1f} deg)',
                )
            return self._state

        if self._state == NavState.VERIFYING_GOAL:
            if distance_m > self.params.goal_tolerance:
                self._verify_started_at = None
                if abs(heading_error_rad) > self.params.realign_threshold_rad:
                    self._transition(
                        NavState.ALIGNING_TO_GOAL,
                        now_sec,
                        f'Exited goal radius during verify ({distance_m:.3f} m)',
                    )
                else:
                    self._transition(
                        NavState.FINAL_APPROACH,
                        now_sec,
                        f'Exited goal radius during verify ({distance_m:.3f} m)',
                    )
                return self._state

            if rover_speed_mps > self.params.max_goal_verify_speed:
                # Wait until rover settles before starting/advancing verification dwell timer
                self._verify_started_at = now_sec
                return self._state

            if self._verify_started_at is None:
                self._verify_started_at = now_sec

            elapsed = now_sec - self._verify_started_at
            self._last_verify_elapsed = elapsed
            if elapsed >= self.params.goal_verification_duration:
                self._goal_set = False
                self._transition(
                    NavState.GOAL_REACHED,
                    now_sec,
                    f'Goal verified for {elapsed:.2f}s at distance {distance_m:.3f} m',
                )
            return self._state

        if self._state == NavState.GOAL_REACHED:
            if self._goal_set:
                self._transition(NavState.GOAL_RECEIVED, now_sec, 'New goal loaded')
            return self._state

        return self._state
