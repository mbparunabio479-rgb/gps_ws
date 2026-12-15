from irc_gps_navigation.serial_protocol import (
    FLAG_ESTOP,
    FLAG_NONE,
    MODE_AUTONOMOUS,
    MODE_MANUAL,
    crc16_modbus,
    encode_command_frame,
    parse_status_line,
)


def test_encode_command_frame_crc_roundtrip():
    frame = encode_command_frame(42, MODE_AUTONOMOUS, 0.5, -0.25, FLAG_NONE)
    text = frame.decode('ascii').strip()
    assert text.startswith('$QCMD,42,1,500,-250,0*')
    body, crc_hex = text[1:].split('*')
    assert int(crc_hex, 16) == crc16_modbus(body.encode('ascii'))


def test_encode_clamps_bounds():
    frame = encode_command_frame(1, MODE_MANUAL, 5.0, -5.0, FLAG_ESTOP)
    text = frame.decode('ascii').strip()
    assert text.startswith('$QCMD,1,0,1000,-1000,1*')


def test_parse_status_line_valid_and_rejections():
    body = 'QSTAT,10,1,0,1,0,1200,1200'
    crc = crc16_modbus(body.encode('ascii'))
    valid_line = f'${body}*{crc:04X}\n'

    parsed = parse_status_line(valid_line)
    assert parsed is not None
    assert parsed.seq == 10
    assert parsed.active_mode == MODE_AUTONOMOUS
    assert parsed.estop is False
    assert parsed.ros_ok is True
    assert parsed.ps5_ok is False
    assert parsed.left_pwm == 1200
    assert parsed.right_pwm == 1200

    # Corrupt CRC rejected
    assert parse_status_line(f'${body}*0000\n') is None
    # Debug comment lines rejected
    assert parse_status_line('# [BUS 1 - LEFT] ID 3 Init: OK\n') is None
    # Partial/malformed lines rejected
    assert parse_status_line('$QSTAT,10,1*FFFF\n') is None
