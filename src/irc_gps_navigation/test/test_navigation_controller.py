import math

from irc_gps_navigation.heading_controller import HeadingController, HeadingParams
from irc_gps_navigation.localization_monitor import (
    GpsQuality,
    LocalizationMonitor,
    LocalizationParams,
)
from irc_gps_navigation.navigation_controller import (
    NavigationControlLaw,
    NavigationControlParams,
)
from irc_gps_navigation.navigation_state_machine import NavState
from irc_gps_navigation.safety_manager import SafetyManager, SafetyParams


def test_control_law_phases():
    h_ctrl = HeadingController(HeadingParams(max_angular_accel=0.0))
    law = NavigationControlLaw(
        NavigationControlParams(
            max_linear_speed=0.30,
            min_linear_speed=0.05,
            final_approach_distance=2.0,
            final_approach_speed=0.08,
        ),
        h_ctrl,
    )

    # ALIGNING_TO_GOAL: zero linear velocity, non-zero angular
    lin, ang = law.compute_desired_velocity(
        NavState.ALIGNING_TO_GOAL, distance_m=10.0, heading_error_rad=0.5, dt=0.05
    )
    assert lin == 0.0
    assert ang > 0.0

    # MOVING_TO_GOAL: moves forward + corrects heading
    lin_m, ang_m = law.compute_desired_velocity(
        NavState.MOVING_TO_GOAL, distance_m=10.0, heading_error_rad=0.05, dt=0.05
    )
    assert lin_m > 0.2
    assert ang_m > 0.0

    # FINAL_APPROACH: slower than cruising speed
    lin_f, _ = law.compute_desired_velocity(
        NavState.FINAL_APPROACH, distance_m=0.8, heading_error_rad=0.0, dt=0.05
    )
    assert 0.05 <= lin_f <= 0.08

    # Stopped/verify states -> zero
    for st in (
        NavState.VERIFYING_GOAL,
        NavState.GOAL_REACHED,
        NavState.STOPPED,
        NavState.EMERGENCY_STOP,
        NavState.SENSOR_FAILURE,
    ):
        assert law.compute_desired_velocity(st, 0.2, 0.1, 0.05) == (0.0, 0.0)


def test_localization_monitor_distinguishes_rtk_fix_vs_float():
    mon = LocalizationMonitor(
        LocalizationParams(
            position_update_timeout=1.0,
            imu_update_timeout=0.5,
            min_gps_quality='RTK_FIX',
            max_position_covariance=0.5,
        )
    )
    mon.update_imu_quaternion(0.0, 0.0, 0.0, 1.0, 0.0, stamp_sec=10.0)
    # Both RTK FLOAT and RTK FIX emit NavSatStatus.STATUS_GBAS_FIX == 2
    mon.update_gps(11.0, 76.9, 300.0, navsat_status=2, covariance_xx=0.01, covariance_yy=0.01, covariance_type=2, stamp_sec=10.0)

    # GGA quality 5 (RTK FLOAT) must NOT pass RTK_FIX threshold!
    mon.update_gga_quality(5, stamp_sec=10.0, satellites=14)
    h_float = mon.evaluate(now_sec=10.1)
    assert h_float.gps_quality == GpsQuality.RTK_FLOAT
    assert h_float.gps_quality_ok is False

    # GGA quality 4 (RTK FIX) passes!
    mon.update_gga_quality(4, stamp_sec=10.0, satellites=14)
    h_fix = mon.evaluate(now_sec=10.1)
    assert h_fix.gps_quality == GpsQuality.RTK_FIX
    assert h_fix.gps_quality_ok is True

    # Stale GPS fails!
    h_stale = mon.evaluate(now_sec=11.5)
    assert h_stale.gps_valid is False
    assert h_stale.gps_quality_ok is False

    # max_position_covariance <= 0 disables covariance cap for ANY_FIX bench testing
    mon_nocov = LocalizationMonitor(
        LocalizationParams(
            position_update_timeout=2.5,
            imu_update_timeout=1.5,
            min_gps_quality='ANY_FIX',
            max_position_covariance=0.0,
        )
    )
    mon_nocov.update_imu_quaternion(0.0, 0.0, 0.0, 1.0, 0.0, stamp_sec=10.0)
    mon_nocov.update_gps(11.0, 76.9, 300.0, navsat_status=0, covariance_xx=7e8, covariance_yy=7e8, covariance_type=1, stamp_sec=10.0)
    mon_nocov.update_gga_quality(1, stamp_sec=10.0, satellites=6)
    h_nocov = mon_nocov.evaluate(now_sec=10.1)
    assert h_nocov.gps_quality_ok is True


def test_single_fix_accepts_single_and_upgrades_to_rtk():
    mon = LocalizationMonitor(
        LocalizationParams(
            position_update_timeout=2.5,
            imu_update_timeout=1.5,
            min_gps_quality='SINGLE_FIX',
            max_position_covariance=0.0,
        )
    )
    mon.update_imu_quaternion(0.0, 0.0, 0.0, 1.0, 0.0, stamp_sec=10.0)
    mon.update_gps(11.0, 76.9, 300.0, navsat_status=0, covariance_xx=25.0, covariance_yy=25.0, covariance_type=1, stamp_sec=10.0)

    # NO_FIX rejected
    mon.update_gga_quality(0, stamp_sec=10.0, satellites=2)
    assert mon.evaluate(now_sec=10.1).gps_quality_ok is False

    # SINGLE (GPS_3D = 1), RTK_FLOAT (5), and RTK_FIX (4) all accepted
    for q_code in (1, 2, 5, 4):
        mon.update_gga_quality(q_code, stamp_sec=10.0, satellites=8)
        h = mon.evaluate(now_sec=10.1)
        assert h.gps_quality_ok is True


def test_safety_manager_estop_and_ramping():
    safety = SafetyManager(
        SafetyParams(
            max_linear_speed=0.30,
            max_angular_speed=0.30,
            max_linear_accel=0.50,
            max_linear_decel=1.00,
            max_angular_accel=1.00,
        )
    )
    # Disarmed -> forced zero
    assert safety.filter_command(0.3, 0.2, dt=0.1, allow_motion=False) == (0.0, 0.0)

    # Armed + smooth ramp: 0 -> 0.5 * 0.1 = 0.05 in 0.1s
    safety.arm()
    lin, ang = safety.filter_command(0.30, 0.20, dt=0.1, allow_motion=True)
    assert lin == 0.05
    assert ang == 0.10

    # E-stop latches and refuses arming until reset
    safety.trigger_estop('Test E-stop')
    assert safety.arm() is False
    assert safety.filter_command(0.30, 0.20, dt=0.1, allow_motion=False) == (0.0, 0.0)

    safety.reset_estop()
    assert safety.estop_active is False
    assert safety.armed is False
    assert safety.arm() is True


def test_safety_manager_coast_never_bypasses_estop_or_imu():
    from irc_gps_navigation.localization_monitor import LocalizationHealth
    safety = SafetyManager(SafetyParams(require_esp32_heartbeat=False))
    bad_gps_good_imu = LocalizationHealth(
        sensors_available=True,
        gps_valid=False,
        gps_quality_ok=False,
        imu_valid=True,
        gps_quality=GpsQuality.NO_FIX,
        gps_quality_label='NO_FIX',
        gps_age_sec=2.0,
        imu_age_sec=0.05,
        horizontal_cov_m2=100.0,
        failure_reason='NO_FIX',
    )
    bad_imu = LocalizationHealth(
        sensors_available=True,
        gps_valid=False,
        gps_quality_ok=False,
        imu_valid=False,
        gps_quality=GpsQuality.NO_FIX,
        gps_quality_label='NO_FIX',
        gps_age_sec=2.0,
        imu_age_sec=5.0,
        horizontal_cov_m2=100.0,
        failure_reason='IMU stale',
    )
    # Disarmed -> blocked even with allow_gps_coast=True
    allowed, _ = safety.check_motion_allowed(bad_gps_good_imu, 10.0, False, allow_gps_coast=True)
    assert allowed is False

    # Armed + valid IMU + coast -> allowed
    safety.arm()
    allowed, _ = safety.check_motion_allowed(bad_gps_good_imu, 10.0, False, allow_gps_coast=True)
    assert allowed is True

    # Armed + bad IMU + coast -> blocked!
    allowed, _ = safety.check_motion_allowed(bad_imu, 10.0, False, allow_gps_coast=True)
    assert allowed is False

    # E-STOP + valid IMU + coast -> MUST BE BLOCKED!
    safety.trigger_estop('Operator E-STOP')
    allowed, _ = safety.check_motion_allowed(bad_gps_good_imu, 10.0, False, allow_gps_coast=True)
    assert allowed is False
