#!/usr/bin/env python3
"""Standalone PySerial bench test utility for QBotix Ares ESP32-S3 (run from laptop/AGX).

No ROS 2 required. Uses the exact same CRC-16 framed protocol as serial_bridge.py.
Example:
  python3 laptop_esp32_test.py --port /dev/ttyACM0 --baud 115200
"""

import argparse
import sys
import threading
import time

import serial

try:  # installed ROS package
    from irc_gps_navigation.serial_protocol import (
        FLAG_CLEAR_ESTOP,
        FLAG_ESTOP,
        FLAG_NONE,
        MODE_AUTONOMOUS,
        MODE_MANUAL,
        encode_command_frame,
        parse_status_line,
    )
except ModuleNotFoundError:  # standalone: serial_protocol.py sitting next to this script
    from serial_protocol import (
        FLAG_CLEAR_ESTOP,
        FLAG_ESTOP,
        FLAG_NONE,
        MODE_AUTONOMOUS,
        MODE_MANUAL,
        encode_command_frame,
        parse_status_line,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description='QBotix Ares ESP32-S3 PySerial Bench Tester')
    parser.add_argument('--port', default='/dev/ttyUSB0', help='ESP32 serial port')
    parser.add_argument('--baud', type=int, default=115200, help='Serial baud rate')
    args = parser.parse_args()

    print(f'Opening {args.port} @ {args.baud} baud...')
    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    time.sleep(0.3)

    state = {
        'running': True,
        'mode': MODE_AUTONOMOUS,
        'lin': 0.0,
        'ang': 0.0,
        'flags': FLAG_NONE,
        'pause_tx': False,
        'seq': 0,
    }
    lock = threading.Lock()

    def tx_rx_worker() -> None:
        while state['running']:
            with lock:
                pause = state['pause_tx']
                if not pause:
                    state['seq'] = (state['seq'] + 1) & 0xFFFF
                    frame = encode_command_frame(
                        state['seq'], state['mode'], state['lin'], state['ang'], state['flags']
                    )
                    if state['flags'] & FLAG_CLEAR_ESTOP:
                        state['flags'] &= ~FLAG_CLEAR_ESTOP
                else:
                    frame = None

            if frame is not None:
                ser.write(frame)

            while ser.in_waiting > 0:
                line = ser.readline().decode('ascii', errors='replace').strip()
                if not line:
                    continue
                if line.startswith('#'):
                    print(f'\r{line}')
                else:
                    stat = parse_status_line(line)
                    if stat is not None:
                        mode_s = 'AUTO' if stat.active_mode == MODE_AUTONOMOUS else 'MANUAL'
                        print(
                            f'\r[STAT] mode={mode_s} estop={stat.estop} ros_ok={stat.ros_ok} '
                            f'ps5={stat.ps5_ok} L_PWM={stat.left_pwm} R_PWM={stat.right_pwm}   ',
                            end='',
                            flush=True,
                        )
            time.sleep(0.05)  # 20 Hz heartbeat

    worker = threading.Thread(target=tx_rx_worker, daemon=True)
    worker.start()

    print('\n=== PHASE 4 MOTOR BENCH TEST (WHEELS OFF GROUND!) ===')
    print('Commands:')
    print('  f <spd>   : Forward (0.0..1.0, e.g. f 0.2)')
    print('  b <spd>   : Reverse (e.g. b 0.2)')
    print('  ccw <spd> : Rotate Left / CCW (+angular, e.g. ccw 0.2)')
    print('  cw <spd>  : Rotate Right / CW (-angular, e.g. cw 0.2)')
    print('  s         : Zero velocity (active dynamic brake)')
    print('  estop     : Latch E-STOP')
    print('  clear     : Clear E-STOP')
    print('  manual    : Switch to MANUAL (PS5)')
    print('  auto      : Switch to AUTONOMOUS')
    print('  drop      : Pause TX for 2s to test ESP32 500ms watchdog')
    print('  q         : Stop and exit\n')

    try:
        while True:
            raw = input('\ncmd> ').strip().lower()
            parts = raw.split()
            if not parts:
                continue
            cmd = parts[0]
            try:
                val = float(parts[1]) if len(parts) > 1 else 0.2
            except ValueError:
                print('Speed must be a number 0.0..1.0')
                continue
            val = max(0.0, min(1.0, val))

            with lock:
                if cmd == 'f':
                    state['mode'] = MODE_AUTONOMOUS
                    state['lin'], state['ang'] = val, 0.0
                elif cmd == 'b':
                    state['mode'] = MODE_AUTONOMOUS
                    state['lin'], state['ang'] = -val, 0.0
                elif cmd == 'ccw':
                    state['mode'] = MODE_AUTONOMOUS
                    state['lin'], state['ang'] = 0.0, val
                elif cmd == 'cw':
                    state['mode'] = MODE_AUTONOMOUS
                    state['lin'], state['ang'] = 0.0, -val
                elif cmd == 's':
                    state['lin'], state['ang'] = 0.0, 0.0
                elif cmd == 'estop':
                    state['lin'], state['ang'] = 0.0, 0.0
                    state['flags'] |= FLAG_ESTOP
                elif cmd == 'clear':
                    state['flags'] = FLAG_CLEAR_ESTOP
                elif cmd == 'manual':
                    state['mode'] = MODE_MANUAL
                    state['lin'], state['ang'] = 0.0, 0.0
                elif cmd == 'auto':
                    state['mode'] = MODE_AUTONOMOUS
                elif cmd == 'drop':
                    print('Pausing TX for 2.0s to verify ESP32 watchdog stops motors...')
                    state['pause_tx'] = True
                elif cmd == 'q':
                    state['lin'], state['ang'] = 0.0, 0.0
                    state['mode'] = MODE_MANUAL
                    break
                else:
                    print('Unknown command')

            if cmd == 'drop':
                time.sleep(2.0)
                with lock:
                    state['pause_tx'] = False
                print('TX resumed.')
    except KeyboardInterrupt:
        pass
    finally:
        with lock:
            state['lin'], state['ang'] = 0.0, 0.0
            state['mode'] = MODE_MANUAL
            state['running'] = False
        time.sleep(0.1)
        ser.write(encode_command_frame(0, MODE_MANUAL, 0.0, 0.0, FLAG_NONE))
        ser.flush()
        ser.close()
        print('\nDisconnected safely.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
