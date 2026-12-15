"""Emlid Reach M+/M2 NMEA serial driver with explicit RTK quality publishing."""

import re
import time
from typing import Optional, Tuple

import rclpy
import serial
from nmea_msgs.msg import Sentence
from std_msgs.msg import Float32, String, UInt8

from libnmea_navsat_driver.checksum_utils import check_nmea_checksum
from libnmea_navsat_driver.driver import Ros2NMEADriver


GGA_QUALITY_MAP = {
    0: 'NO_FIX',
    1: 'GPS_3D',
    2: 'DGPS',
    4: 'RTK_FIX',
    5: 'RTK_FLOAT',
    9: 'WAAS',
}

_GGA_PATTERN = re.compile(r'^\$(?:GP|GN|GL|GA|GB)GGA,')


def parse_gga_quality_fields(nmea_sentence: str) -> Optional[Tuple[int, int, float]]:
    """Extract (fix_quality, num_satellites, hdop) from a GGA NMEA sentence.

    Returns None if the sentence is not a valid GGA sentence.
    """
    if not _GGA_PATTERN.match(nmea_sentence):
        return None
    body = nmea_sentence.split('*', 1)[0]
    fields = body.split(',')
    if len(fields) < 9:
        return (0, 0, float('nan'))

    try:
        quality = int(fields[6]) if fields[6] else 0
    except ValueError:
        quality = 0

    try:
        sats = int(fields[7]) if fields[7] else 0
    except ValueError:
        sats = 0

    try:
        hdop = float(fields[8]) if fields[8] else float('nan')
    except ValueError:
        hdop = float('nan')

    return (quality, sats, hdop)


class EmlidNmeaDriver(Ros2NMEADriver):
    """NMEA serial driver publishing /fix plus explicit GGA RTK status topics."""

    def __init__(self) -> None:
        super().__init__()
        self.frame_id = self.get_frame_id()
        self.serial_port = str(self.declare_parameter('port', '/dev/ttyACM0').value)
        self.serial_baud = int(self.declare_parameter('baud', 115200).value)
        self.reconnect_interval_sec = float(
            self.declare_parameter('reconnect_interval_sec', 2.0).value
        )

        self.nmea_pub = self.create_publisher(Sentence, 'nmea_sentence', 10)
        self.quality_pub = self.create_publisher(UInt8, '/gps/fix_quality', 10)
        self.rtk_state_pub = self.create_publisher(String, '/gps/rtk_state', 10)
        self.sat_pub = self.create_publisher(UInt8, '/gps/satellites', 10)
        self.hdop_pub = self.create_publisher(Float32, '/gps/hdop', 10)

    def process_nmea_line(self, raw_line: str) -> None:
        """Process a single trimmed NMEA sentence string."""
        line = raw_line.strip()
        if not line.startswith('$'):
            return

        now = self.get_clock().now().to_msg()

        sentence_msg = Sentence()
        sentence_msg.header.stamp = now
        sentence_msg.header.frame_id = self.frame_id
        sentence_msg.sentence = line
        self.nmea_pub.publish(sentence_msg)

        if not check_nmea_checksum(line):
            self.get_logger().warn(
                f'Invalid NMEA checksum: {line}', throttle_duration_sec=5.0
            )
            return

        gga_info = parse_gga_quality_fields(line)
        if gga_info is not None:
            quality, sats, hdop = gga_info
            q_msg = UInt8()
            q_msg.data = max(0, min(255, quality))
            self.quality_pub.publish(q_msg)

            state_msg = String()
            state_msg.data = GGA_QUALITY_MAP.get(quality, f'UNKNOWN_{quality}')
            self.rtk_state_pub.publish(state_msg)

            sat_msg = UInt8()
            sat_msg.data = max(0, min(255, sats))
            self.sat_pub.publish(sat_msg)

            hdop_msg = Float32()
            hdop_msg.data = float(hdop)
            self.hdop_pub.publish(hdop_msg)

            if quality == 0:
                self.get_logger().warn(
                    'GPS reports NO_FIX (GGA quality=0). Waiting for sky view...',
                    throttle_duration_sec=5.0,
                )

        try:
            self.add_sentence(line, self.frame_id, timestamp=now)
        except ValueError:
            self.get_logger().debug(
                f'Incomplete NMEA fields (normal during cold start): {line}',
                throttle_duration_sec=5.0,
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    driver = EmlidNmeaDriver()

    ser: Optional[serial.Serial] = None
    try:
        while rclpy.ok():
            if ser is None or not ser.is_open:
                try:
                    ser = serial.Serial(
                        port=driver.serial_port,
                        baudrate=driver.serial_baud,
                        timeout=1.0,
                    )
                    driver.get_logger().info(
                        f'Connected to Emlid GPS on {driver.serial_port} @ {driver.serial_baud} baud.'
                    )
                except serial.SerialException as exc:
                    driver.get_logger().error(
                        f'Cannot open GPS port {driver.serial_port}: {exc}. '
                        f'Retrying in {driver.reconnect_interval_sec:.1f}s...',
                        throttle_duration_sec=5.0,
                    )
                    rclpy.spin_once(driver, timeout_sec=0.05)
                    time.sleep(driver.reconnect_interval_sec)
                    continue

            try:
                raw_bytes = ser.readline()
                if raw_bytes:
                    line = raw_bytes.decode('utf-8', errors='replace')
                    driver.process_nmea_line(line)
            except serial.SerialException as exc:
                driver.get_logger().error(f'GPS serial read error: {exc}. Reconnecting...')
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(driver.reconnect_interval_sec)
            except Exception as exc:
                driver.get_logger().error(f'Unexpected GPS driver error: {exc}')

            rclpy.spin_once(driver, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        if ser is not None and ser.is_open:
            ser.close()
        driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
