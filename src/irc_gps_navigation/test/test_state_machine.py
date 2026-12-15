import math

from irc_gps_navigation.navigation_state_machine import (
    NavigationStateMachine,
    NavState,
    StateMachineParams,
)


def _make_fsm(**kwargs):
    params = StateMachineParams(
        goal_tolerance=0.5,
        final_approach_distance=2.0,
        heading_tolerance_rad=math.radians(5.0),
        realign_threshold_rad=math.radians(20.0),
        goal_verification_duration=2.0,
        max_goal_verify_speed=0.15,
        rotation_timeout_sec=10.0,
    )
    for k, v in kwargs.items():
        setattr(params, k, v)
    logs = []
    return NavigationStateMachine(params, log_fn=logs.append), logs


def test_full_nominal_mission_and_new_goal():
    fsm, _ = _make_fsm()
    assert fsm.state == NavState.WAITING_FOR_SENSORS

    # Sensors arrive, no RTK yet -> WAITING_FOR_GPS_QUALITY
    s = fsm.step(1.0, True, True, False, True, None, None, 0.0)
    assert s == NavState.WAITING_FOR_GPS_QUALITY

    # Goal entered while waiting -> GOAL_RECEIVED, then READY_TO_START once RTK arrives
    fsm.set_goal(1.5)
    assert fsm.state == NavState.GOAL_RECEIVED
    s = fsm.step(2.0, True, True, True, True, 10.0, math.radians(45.0), 0.0)
    assert s == NavState.READY_TO_START

    # Does not move until explicit START
    s = fsm.step(3.0, True, True, True, True, 10.0, math.radians(45.0), 0.0)
    assert s == NavState.READY_TO_START

    assert fsm.request_start(3.1) is True
    s = fsm.step(3.2, True, True, True, True, 10.0, math.radians(45.0), 0.0)
    assert s == NavState.ALIGNING_TO_GOAL

    # Aligned within 5 deg -> MOVING_TO_GOAL
    s = fsm.step(4.0, True, True, True, True, 10.0, math.radians(3.0), 0.0)
    assert s == NavState.MOVING_TO_GOAL

    # Enter final approach (< 2.0 m)
    s = fsm.step(5.0, True, True, True, True, 1.5, math.radians(2.0), 0.2)
    assert s == NavState.FINAL_APPROACH

    # Enter goal tolerance (< 0.5 m) -> VERIFYING_GOAL
    s = fsm.step(6.0, True, True, True, True, 0.3, math.radians(1.0), 0.05)
    assert s == NavState.VERIFYING_GOAL

    # Exit goal radius during verification -> returns to FINAL_APPROACH!
    s = fsm.step(6.5, True, True, True, True, 0.65, math.radians(2.0), 0.05)
    assert s == NavState.FINAL_APPROACH

    # Re-enter and dwell for 2.0 seconds -> GOAL_REACHED
    s = fsm.step(7.0, True, True, True, True, 0.25, 0.0, 0.02)
    assert s == NavState.VERIFYING_GOAL
    s = fsm.step(8.0, True, True, True, True, 0.20, 0.0, 0.01)
    assert s == NavState.VERIFYING_GOAL
    s = fsm.step(9.1, True, True, True, True, 0.18, 0.0, 0.01)
    assert s == NavState.GOAL_REACHED

    # Enter another goal after completion
    fsm.set_goal(10.0)
    assert fsm.state == NavState.GOAL_RECEIVED
    s = fsm.step(10.1, True, True, True, True, 8.0, 0.0, 0.0)
    assert s == NavState.READY_TO_START


def test_sensor_failure_and_estop_latch():
    fsm, _ = _make_fsm()
    fsm.set_goal(1.0)
    fsm.step(1.1, True, True, True, True, 5.0, 0.5, 0.0)
    fsm.step(1.2, True, True, True, True, 5.0, 0.5, 0.0)
    assert fsm.state == NavState.READY_TO_START
    fsm.request_start(1.3)
    fsm.step(1.4, True, True, True, True, 5.0, 0.5, 0.0)
    assert fsm.state == NavState.ALIGNING_TO_GOAL

    # GPS lost mid-motion -> SENSOR_FAILURE, does NOT auto-resume if GPS returns!
    s = fsm.step(2.0, True, False, False, True, None, None, 0.0, 'GPS stale')
    assert s == NavState.SENSOR_FAILURE
    s = fsm.step(2.5, True, True, True, True, 5.0, 0.5, 0.0)
    assert s == NavState.SENSOR_FAILURE

    # Explicit reset clears SENSOR_FAILURE to STOPPED -> READY_TO_START
    fsm.reset_from_estop_or_failure(3.0)
    assert fsm.state == NavState.STOPPED

    # E-STOP latches until explicit reset
    fsm.trigger_estop(4.0, 'Manual Estop')
    assert fsm.state == NavState.EMERGENCY_STOP
    assert fsm.request_start(4.1) is False
    fsm.step(4.2, True, True, True, True, 5.0, 0.0, 0.0)
    assert fsm.state == NavState.EMERGENCY_STOP


def test_rotation_timeout_stops_rover():
    fsm, _ = _make_fsm(rotation_timeout_sec=5.0)
    fsm.set_goal(1.0)
    fsm.step(1.0, True, True, True, True, 5.0, 1.0, 0.0)
    fsm.step(1.1, True, True, True, True, 5.0, 1.0, 0.0)
    fsm.request_start(1.2)
    fsm.step(1.3, True, True, True, True, 5.0, 1.0, 0.0)
    assert fsm.state == NavState.ALIGNING_TO_GOAL

    s = fsm.step(7.0, True, True, True, True, 5.0, 1.0, 0.0)
    assert s == NavState.STOPPED
