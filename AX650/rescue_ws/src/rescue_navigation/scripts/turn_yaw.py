#!/usr/bin/env python3
"""Send one AA55 relative yaw command to the STM32 and watch its heartbeat."""
import argparse
import fcntl
import os
import select
import struct
import termios
import time

from chassis_serial import CMD_STOP, HEADER, STATUS, crc8, encode_frame

PORT = '/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.1:1.0-port0'
TURN = 0x05
IMU_DIAG = 0x85
IMU_ERRORS = {
    1: 'QMI8658B did not return a ready sample during calibration',
    2: 'QMI8658B sample read failed during calibration',
    3: 'QMI8658B chip ID not detected at 0x6A or 0x6B',
    4: 'QMI8658B register configuration failed',
    5: 'fewer than 300 valid samples during calibration',
    7: 'IMU I2C lines not released at startup',
    8: 'IMU samples failed the stationary calibration checks',
    9: 'calibration passed but no fresh IMU sample within 70 ms',
}
IMU_READY, TURNING, DONE, ERROR = 8, 16, 32, 64


def turn(fd, angle):
    rx = bytearray()
    deadline = time.monotonic() + 1.5
    sent = active = False
    not_ready = False
    try:
        while time.monotonic() < deadline:
            if not select.select([fd], [], [], 0.2)[0]:
                if sent:
                    raise SystemExit('Lost STM32 heartbeat.')
                continue
            data = os.read(fd, 4096)
            if not data:
                raise SystemExit('Serial port disconnected.')
            rx.extend(data)
            while len(rx) >= 6:
                if (rx[:2] != HEADER or rx[2] not in (STATUS, IMU_DIAG)
                        or crc8(rx[2:5]) != rx[5]):
                    del rx[0]
                    continue
                kind, flags, feedback = rx[2:5]
                del rx[:6]
                if kind == IMU_DIAG:
                    reason = IMU_ERRORS.get(flags, f'unknown IMU error {flags}')
                    raise SystemExit(f'Board IMU not ready [{flags}]: {reason}. Address=0x{feedback:02X}')
                if not sent:
                    if not flags & IMU_READY:
                        not_ready = True
                        continue
                    if angle is None:
                        print(f'Board IMU ready. flags=0x{flags:02X} feedback=0x{feedback:02X}')
                        return
                    if not_ready:
                        raise SystemExit('IMU readiness changed. No turn sent, retry when stable.')
                    if flags & (TURNING | 5) or not feedback & 1:
                        raise SystemExit('Chassis busy or in fault.')
                    frame = encode_frame(TURN, struct.pack('<h', angle))
                    if os.write(fd, frame) != len(frame):
                        raise SystemExit('Incomplete UART write.')
                    sent = True
                    rx.clear()
                    print('TX', frame.hex(' ').upper(), flush=True)
                    break
                if flags & ERROR:
                    raise SystemExit('STM32 reported a turn error.')
                if flags & TURNING:
                    if not active:
                        deadline = time.monotonic() + 4 + abs(angle) * 0.0075
                        active = True
                elif active:
                    if not flags & DONE:
                        raise SystemExit('Turn cancelled.')
                    if feedback & 1:
                        sent = False
                        print('STM32: turn complete, wheels stopped.')
                        return
        if not_ready:
            raise SystemExit('Board IMU not ready. Heartbeat received, no 0x85 diagnostic frame.')
        raise SystemExit('Timed out waiting for STM32.')
    finally:
        if sent:
            os.write(fd, encode_frame(CMD_STOP))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('degrees', type=float, nargs='?', help='relative angle, clockwise negative')
    mode.add_argument('--status', action='store_true', help='read IMU status without transmitting')
    parser.add_argument('--port', default=PORT)
    args = parser.parse_args()
    if not args.status and not 1 <= abs(args.degrees) <= 360:
        parser.error('Expected 1 to 360 degrees in either direction.')
    access = os.O_RDONLY if args.status else os.O_RDWR
    with os.fdopen(os.open(args.port, access | os.O_NOCTTY), 'rb' if args.status else 'r+b', buffering=0) as stream:
        fd = stream.fileno()
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Chassis UART already open. Stop chassis_serial first.')
        old = termios.tcgetattr(fd)
        raw = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
               termios.B115200, termios.B115200, old[6][:]]
        raw[6][termios.VMIN] = 1
        raw[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSAFLUSH, raw)
        try:
            turn(fd, None if args.status else round(args.degrees * 10))
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


if __name__ == '__main__':
    main()
