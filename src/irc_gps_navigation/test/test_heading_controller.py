import math
import pytest

from irc_gps_navigation.heading_controller import (
    HeadingController,
    HeadingParams,
    enu_yaw_to_compass_deg,
    quaternion_to_euler,
    wrap_to_pi,
)


def test_wrap_to_pi():
    assert wrap_to_pi(0.0) == pytest.approx(0.0)
    assert wrap_to_pi(3.0 * math.pi) == pytest.approx(math.pi, abs=1e-9)
    assert wrap_to_pi(-3.0 * math.pi / 2.0) == pytest.approx(math.pi / 2.0, abs=1e-9)
    assert wrap_to_pi(math.radians(350.0)) == pytest.approx(math.radians(-10.0), abs=1e-9)


def test_quaternion_to_euler_cardinal_directions():
    # Identity -> 0 deg ENU (East)
    r, p, y = quaternion_to_euler(0.0, 0.0, 0.0, 1.0)
    assert r == pytest.approx(0.0)
    assert p == pytest.approx(0.0)
    assert y == pytest.approx(0.0)
    assert enu_yaw_to_compass_deg(y) == pytest.approx(90.0)

    # +90 deg Z -> +pi/2 ENU (North, Compass 0 deg)
    half = math.pi / 4.0
    _, _, y_n = quaternion_to_euler(0.0, 0.0, math.sin(half), math.cos(half))
    assert y_n == pytest.approx(math.pi / 2.0)
    assert enu_yaw_to_compass_deg(y_n) == pytest.approx(0.0)

    # -90 deg Z -> -pi/2 ENU (South, Compass 180 deg)
    _, _, y_s = quaternion_to_euler(0.0, 0.0, math.sin(-half), math.cos(-half))
    assert y_s == pytest.approx(-math.pi / 2.0)
    assert enu_yaw_to_compass_deg(y_s) == pytest.approx(180.0)


def test_quaternion_invalid_raises():
    with pytest.raises(ValueError):
        quaternion_to_euler(0.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        quaternion_to_euler(float('nan'), 0.0, 0.0, 1.0)


def test_all_five_target_direction_cases():
    ctrl = HeadingController(HeadingParams())

    # Case 1: Goal directly ahead (both East)
    assert ctrl.compute_heading_error(0.0, 0.0) == pytest.approx(0.0)

    # Case 2: Goal directly behind (current East, goal West)
    err_behind = ctrl.compute_heading_error(math.pi, 0.0)
    assert abs(err_behind) == pytest.approx(math.pi)

    # Case 3: Goal on left (current East 0, goal North +pi/2 -> +pi/2 CCW)
    err_left = ctrl.compute_heading_error(math.pi / 2.0, 0.0)
    assert err_left == pytest.approx(math.pi / 2.0)
    assert ctrl.compute_angular_command(err_left, dt=0.0, is_aligning=True) > 0.0

    # Case 4: Goal on right (current North +pi/2, goal East 0 -> -pi/2 CW)
    err_right = ctrl.compute_heading_error(0.0, math.pi / 2.0)
    assert err_right == pytest.approx(-math.pi / 2.0)
    ctrl.reset()
    assert ctrl.compute_angular_command(err_right, dt=0.0, is_aligning=True) < 0.0

    # Case 5: Arbitrary shortest-path wrap across +-180 deg
    # Current +170 deg, target -170 deg -> shortest is +20 deg CCW, NOT -340 deg
    err_wrap = ctrl.compute_heading_error(math.radians(-170.0), math.radians(170.0))
    assert err_wrap == pytest.approx(math.radians(20.0), abs=1e-9)


def test_angular_deadband_min_speed_and_clamp():
    ctrl = HeadingController(
        HeadingParams(
            heading_kp=0.5,
            max_angular_speed=0.30,
            min_effective_angular_speed=0.12,
            angular_deadband_deg=1.5,
            heading_tolerance_deg=5.0,
            max_angular_accel=10.0,
        )
    )
    # Within tolerance during alignment -> 0
    assert ctrl.compute_angular_command(math.radians(4.0), dt=0.05, is_aligning=True) == 0.0

    # Just outside tolerance (6 deg): kp*6deg = 0.052 < min_effective 0.12 -> boosted to 0.12
    cmd = ctrl.compute_angular_command(math.radians(6.0), dt=0.0, is_aligning=True)
    assert cmd == pytest.approx(0.12)

    # Large error -> clamped to max_angular_speed
    cmd_big = ctrl.compute_angular_command(math.radians(-120.0), dt=0.0, is_aligning=True)
    assert cmd_big == pytest.approx(-0.30)
