#!/usr/bin/env python3
"""Publish the arena occupancy for Nav2 without changing the scan matching map."""
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from field_motion import fill_bays


class ArenaMap(Node):
    def __init__(self):
        super().__init__('arena_map')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(OccupancyGrid, 'arena/navigation_map', qos)
        self.create_subscription(OccupancyGrid, 'map', self.publish_map, qos)

    def publish_map(self, source):
        # map_server still owns /map. Work on a separate raster for path planning.
        nav = OccupancyGrid()
        nav.header = source.header
        nav.info = source.info
        nav.data = source.data[:]
        fill_bays(nav)
        self.output.publish(nav)
        self.get_logger().info('Red and blue bays marked occupied on /arena/navigation_map')


def main():
    rclpy.init()
    node = ArenaMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
