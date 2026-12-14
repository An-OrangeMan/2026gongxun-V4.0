#!/usr/bin/env python3
"""Relative turn test using the AX650's JY901P. No Nav2 or STM32 IMU required."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt8

from gc_link import Motion
from field_motion import wrap

USB = '/dev/serial/by-path/platform-xhci-hcd.0.auto-usb-0:1.'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('degrees', type=float, nargs='?', default=-90.,
                        help='relative turn in degrees, clockwise negative (default -90)')
    degrees = parser.parse_args().degrees
    if not 1 <= abs(degrees) <= 90:
        parser.error('Use a relative angle from 1 to 90 degrees in either direction.')
    # Each invocation owns its own cmd_vel topic. The chassis driver also locks the UART.
    namespace = f'/gc_turn_{os.getpid()}'
    rclpy.init(args=[])
    node = rclpy.create_node('vision_turn', namespace=namespace)
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    motion = Motion()
    # JY901P reports at 10 Hz, about 0.82 degrees per sample at one wheel count.
    motion.angle_tolerance = math.radians(.85)
    motion.timeout_s = 4 + .075 * abs(degrees)
    last_yaw = last_status = 0.0
    flags = 0
    drivers = []

    def angle(msg):
        nonlocal last_yaw
        motion.pose = (0.0, 0.0, msg.vector.z, 0.0)
        last_yaw = time.monotonic()

    def status(msg):
        nonlocal flags, last_status
        flags = msg.data
        last_status = time.monotonic()

    node.create_subscription(Vector3Stamped, 'imu/euler', angle, qos_profile_sensor_data)
    node.create_subscription(UInt8, 'chassis/status_flags', status, 1)
    try:
        # Start the IMU only after acquiring the chassis UART and receiving its heartbeat.
        for name, port in [('chassis_serial', '1'), ('jy901p_imu', '2')]:
            drivers.append(subprocess.Popen([
                sys.executable, '-B', str(Path(__file__).with_name(name + '.py')), '--ros-args',
                '-r', '__ns:=' + namespace, '-p', 'port:=' + USB + port + ':1.0-port0']))
            deadline = time.monotonic() + 6
            while not (last_status and cmd.get_subscription_count() and (port == '1' or last_yaw)):
                if drivers[-1].poll() is not None or time.monotonic() > deadline:
                    raise SystemExit(name + ' not ready. Check the port and stop other drivers.')
                rclpy.spin_once(node, timeout_sec=0.05)

        motion.now = time.monotonic()
        motion.request('ROTATE_DEG', degrees, 1)
        print(f'JY901P start {math.degrees(motion.start[2]):.2f} deg, requested {degrees:+g} deg', flush=True)
        stopped_since = None
        while rclpy.ok():
            now = motion.now = time.monotonic()
            if now - last_status > 0.30 or now - last_yaw > 0.30 or flags & 5:
                raise SystemExit('Stopped: missing IMU/chassis data or chassis fault.')
            turned = wrap(motion.pose[2] - motion.start[2])
            if turned * math.copysign(1, degrees) < -min(.10, abs(motion.value) / 2):
                raise SystemExit('Stopped: IMU reports a turn in the opposite direction.')
            _, _, wz = motion.step(stopped_since is not None and now - stopped_since >= 0.2)
            if motion.status == 'FAILED_TIMEOUT':
                raise SystemExit('Stopped: GC turn timed out.')
            # On this chassis 1 encoder count per 10 ms corresponds to 0.143 rad/s.
            # Avoid a zero wheel target as the turn nears its goal.
            if 0 < abs(wz) < .16:
                wz = math.copysign(.16, wz)
            msg = Twist()
            msg.angular.z = float(wz)
            cmd.publish(msg)
            if motion.status == 'DONE':
                print(f'JY901P measured {math.degrees(turned):+.2f} deg relative to start.')
                return
            stopped_since = None if wz else (stopped_since or now)
            while time.monotonic() - now < 0.04:
                rclpy.spin_once(node, timeout_sec=0.005)
    finally:
        if rclpy.ok() and motion.status in ('ACTIVE', 'FAILED_TIMEOUT'):
            cmd.publish(Twist())
            time.sleep(0.08)
        for driver in drivers:
            if driver.poll() is None:
                driver.send_signal(signal.SIGINT)
        for driver in drivers:
            driver.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
