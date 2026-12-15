"""Framed ASCII + Modbus CRC-16 protocol shared by AGX ROS bridge, laptop tool, and ESP32-S3."""

from dataclasses import dataclass
from typing import Optional


MODE_MANUAL = 0
MODE_AUTONOMOUS = 1

FLAG_NONE = 0
FLAG_ESTOP = 1 << 0
FLAG_CLEAR_ESTOP = 1 << 1


def crc16_modbus(data: bytes) -> int:
    """Compute standard Modbus CRC-16 (poly 0xA001, init 0xFFFF) matching ESP32 firmware."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def encode_command_frame(
    seq: int,
    mode: int,
    linear_norm: float,
    angular_norm: float,
    flags: int = FLAG_NONE,
) -> bytes:
    """Encode a framed $QCMD packet with CRC-16 checksum.

    linear_norm and angular_norm are clamped to [-1.0, +1.0] and transmitted in
    milli-units [-1000, +1000] to avoid floating-point parsing ambiguity on ESP32.
    """
    seq_i = int(seq) & 0xFFFF
    mode_i = MODE_AUTONOMOUS if int(mode) == MODE_AUTONOMOUS else MODE_MANUAL
    lin_milli = max(-1000, min(1000, int(round(float(linear_norm) * 1000.0))))
    ang_milli = max(-1000, min(1000, int(round(float(angular_norm) * 1000.0))))
    flags_i = int(flags) & 0xFF

    body = f'QCMD,{seq_i},{mode_i},{lin_milli},{ang_milli},{flags_i}'
    crc = crc16_modbus(body.encode('ascii'))
    return f'${body}*{crc:04X}\n'.encode('ascii')


@dataclass(frozen=True)
class Esp32StatusFrame:
    """Parsed telemetry status frame from ESP32-S3 ($QSTAT)."""

    seq: int
    active_mode: int
    estop: bool
    ros_ok: bool
    ps5_ok: bool
    left_pwm: int
    right_pwm: int


def parse_status_line(line: str) -> Optional[Esp32StatusFrame]:
    """Validate CRC-16 and parse a $QSTAT line from the ESP32-S3.

    Returns None for debug comments ('# ...'), malformed lines, or CRC mismatches.
    """
    stripped = line.strip()
    if not stripped.startswith('$QSTAT,') or '*' not in stripped:
        return None

    body_part, crc_part = stripped[1:].rsplit('*', 1)
    if len(crc_part) != 4:
        return None

    try:
        rx_crc = int(crc_part, 16)
    except ValueError:
        return None

    if crc16_modbus(body_part.encode('ascii')) != rx_crc:
        return None

    fields = body_part.split(',')
    if len(fields) != 8 or fields[0] != 'QSTAT':
        return None

    try:
        return Esp32StatusFrame(
            seq=int(fields[1]),
            active_mode=int(fields[2]),
            estop=bool(int(fields[3])),
            ros_ok=bool(int(fields[4])),
            ps5_ok=bool(int(fields[5])),
            left_pwm=int(fields[6]),
            right_pwm=int(fields[7]),
        )
    except ValueError:
        return None
