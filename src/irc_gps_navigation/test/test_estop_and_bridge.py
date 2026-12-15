"""Regression tests: E-STOP command path, E-STOP reset handshake, bridge angular scaling.

These need rclpy/message packages (present in any ROS 2 Jazzy install).
"""
import types

import pytest

pytest.importorskip('rclpy')

from irc_gps_navigation.navigation_state_machine import NavState  # noqa: E402
from irc_gps_navigation.safety_manager import SafetyManager, SafetyParams  # noqa: E402
from irc_gps_navigation.serial_protocol import FLAG_CLEAR_ESTOP, FLAG_ESTOP  # noqa: E402


def _msg(text):
    return types.SimpleNamespace(data=text)


def test_safety_manager_estop_latches_and_requires_reset():
    sm = SafetyManager(SafetyParams())
    sm.arm()
    sm.trigger_estop('test')  # single-argument signature
    assert sm.estop_active and not sm.armed
    assert sm.arm() is False
    sm.reset_estop()
    assert not sm.estop_active and not sm.armed  # still disarmed until START


def test_controller_estop_does_not_raise():
    from irc_gps_navigation.navigation_controller import GpsWaypointNavigatorNode
    import rclpy
    rclpy.init()
    try:
        node = GpsWaypointNavigatorNode()
        node.trigger_estop('unit test')
        assert node.safety.estop_active
        assert node.fsm.state == NavState.EMERGENCY_STOP
        node.reset_estop()
        assert not node.safety.estop_active
    finally:
        rclpy.shutdown()


class _FakeSerial:
    is_open = True
    in_waiting = 0

    def __init__(self):
        self.frames = []

    def write(self, data):
        self.frames.append(data.decode().strip())

    def readline(self):
        return b''


def _flags(frame):
    return int(frame[1:frame.index('*')].split(',')[5])


def _bridge():
    import rclpy
    from irc_gps_navigation.serial_bridge import SerialBridgeNode
    rclpy.init()
    node = SerialBridgeNode()
    node._ser = _FakeSerial()
    node._ensure_serial = lambda now: True
    return node


@pytest.mark.parametrize('via_topic', [True, False])
def test_clear_estop_reaches_esp32_regardless_of_race(via_topic):
    import rclpy
    node = _bridge()
    try:
        node._on_nav_state(_msg('EMERGENCY_STOP'))
        node._tick()
        assert _flags(node._ser.frames[-1]) & FLAG_ESTOP
        if via_topic:
            node._on_nav_cmd(_msg('RESET'))
            node._tick()  # tick BEFORE the new state arrives: must not drop the clear request
        node._on_nav_state(_msg('STOPPED'))
        node._tick()
        node._tick()
        assert any(_flags(f) & FLAG_CLEAR_ESTOP and not _flags(f) & FLAG_ESTOP
                   for f in node._ser.frames)
    finally:
        rclpy.shutdown()


def test_angular_scaling_is_kinematic():
    import rclpy
    node = _bridge()
    try:
        node.max_linear_speed = 0.30
        node.wheel_separation = 0.5356
        node.linear_cmd_scale = node.angular_cmd_scale = 1.0
        lin, ang = node._twist_to_normalized(0.0, 0.30)
        # 0.30 rad/s -> wheels at +/-0.0803 m/s -> 0.268 of a 0.30 m/s full-scale wheel
        assert lin == 0.0
        assert ang == pytest.approx(0.30 * 0.5 * 0.5356 / 0.30, rel=1e-6)
    finally:
        rclpy.shutdown()
