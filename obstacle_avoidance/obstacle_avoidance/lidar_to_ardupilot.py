#!/usr/bin/env python3
"""Turn a ROS2 lidar scan into the 72 distances that ArduPilot understands."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SECTORS = 72  # one distance for every 5 degrees


def to_sectors(scan):
    """Nearest distance in each sector. Sector 0 is the front, then clockwise."""
    nearest = [math.inf] * SECTORS
    for i, distance in enumerate(scan.ranges):
        if scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + i * scan.angle_increment
            # ROS counts anticlockwise, ArduPilot clockwise. So the sign changes
            sector = round(-math.degrees(angle) / (360 / SECTORS)) % SECTORS
            nearest[sector] = min(nearest[sector], distance)
    return nearest


class LidarToArduPilot(Node):
    def __init__(self):
        super().__init__('lidar_to_ardupilot')
        self.pub = self.create_publisher(LaserScan, '/mavros/obstacle/send', 10)
        self.create_subscription(
            LaserScan, '/lidar/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        out = LaserScan()
        out.header = scan.header
        out.angle_min = 0.0
        out.angle_increment = 2 * math.pi / SECTORS
        out.angle_max = out.angle_increment * (SECTORS - 1)
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        # A value above range_max tells ArduPilot: nothing seen here
        out.ranges = [min(d, scan.range_max + 1.0) for d in to_sectors(scan)]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarToArduPilot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
