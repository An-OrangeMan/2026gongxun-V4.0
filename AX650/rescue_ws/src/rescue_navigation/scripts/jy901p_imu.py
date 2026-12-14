#!/usr/bin/env python3

import math
import os
import select
import struct
import termios

from geometry_msgs.msg import Vector3Stamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


FRAME_SIZE = 11
ACCEL_SCALE = 16.0 * 9.80665 / 32768.0
GYRO_SCALE = math.radians(2000.0) / 32768.0
ANGLE_SCALE = math.pi / 32768.0


class Jy901pImu(Node):
    def __init__(self):
        super().__init__('jy901p_imu')
        self.port = self.declare_parameter(
            'port', '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        ).value
        self.frame_id = self.declare_parameter('frame_id', 'imu_link').value
        self.imu = self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
        self.euler = self.create_publisher(Vector3Stamped, 'imu/euler', qos_profile_sensor_data)
        self.buffer = bytearray()
        self.acceleration = None

    def read_serial(self, fd):
        if not select.select([fd], [], [], 0.0)[0]:
            return
        data = os.read(fd, 4096)
        if not data:
            raise OSError('JY901P serial port disconnected')
        self.buffer.extend(data)

        start = self.buffer.find(b'\x55')
        while start >= 0 and len(self.buffer) - start >= FRAME_SIZE:
            frame = self.buffer[start:start + FRAME_SIZE]
            if 0x50 <= frame[1] <= 0x5F and sum(frame[:10]) % 256 == frame[10]:
                self.publish_frame(frame)
                start = self.buffer.find(b'\x55', start + FRAME_SIZE)
            else:
                self.acceleration = None
                start = self.buffer.find(b'\x55', start + 1)
        del self.buffer[:len(self.buffer) if start < 0 else start]

    def publish_frame(self, frame):
        packet_type = frame[1]
        if packet_type not in (0x51, 0x52, 0x53):
            return
        values = struct.unpack_from('<hhh', frame, 2)
        if packet_type == 0x51:
            self.acceleration = tuple(value * ACCEL_SCALE for value in values)
        elif packet_type == 0x52:
            message = Imu()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.frame_id
            message.orientation_covariance[0] = -1.0
            message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = (
                value * GYRO_SCALE for value in values
            )
            if self.acceleration is None:
                message.linear_acceleration_covariance[0] = -1.0
            else:
                acceleration = message.linear_acceleration
                acceleration.x, acceleration.y, acceleration.z = self.acceleration
            self.acceleration = None
            self.imu.publish(message)
        else:
            self.acceleration = None
            message = Vector3Stamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.frame_id
            message.vector.x, message.vector.y, message.vector.z = (
                value * ANGLE_SCALE for value in values
            )
            self.euler.publish(message)


def main():
    rclpy.init()
    node = Jy901pImu()
    try:
        fd = os.open(node.port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        with os.fdopen(fd, 'rb', buffering=0):
            original = termios.tcgetattr(fd)
            settings = [
                0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                termios.B9600, termios.B9600, original[6][:],
            ]
            settings[6][termios.VMIN] = 1
            settings[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSAFLUSH, settings)
            try:
                node.create_timer(0.01, lambda: node.read_serial(fd))
                node.get_logger().info(f'Reading {node.port} at 9600 8N1 in {node.frame_id}')
                rclpy.spin(node)
            finally:
                termios.tcsetattr(fd, termios.TCSANOW, original)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, termios.error) as error:
        node.get_logger().error(f'{node.port}: {error}')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
