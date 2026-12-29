#!/usr/bin/env python3
"""Take off, fly to a goal with our own map and path planner, and land there."""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from obstacle_avoidance.fly_to_goal import FlyToGoal
from obstacle_avoidance.grid_map import GridMap

MAX_SPEED = 2.0  # m/s
USE_RANGE = 10.0  # ignore anything farther than this, in metres


def rotate(q, x, y):
    """Turn a point in the drone's flat lidar plane into map directions."""
    w, a, b, c = q.w, q.x, q.y, q.z
    return (
        x * (1 - 2 * (b * b + c * c)) + y * 2 * (a * b - w * c),
        x * 2 * (a * b + w * c) + y * (1 - 2 * (a * a + c * c)),
        x * 2 * (a * c - w * b) + y * 2 * (b * c + w * a))


class FlyWithMap(FlyToGoal):
    def __init__(self):
        super().__init__('fly_with_map')
        self.map = GridMap()
        self.mapping = False
        self.velocity_pub = self.create_publisher(
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.create_subscription(
            LaserScan, '/lidar/scan', self.on_lidar, qos_profile_sensor_data)

    def on_lidar(self, scan):
        """Put every lidar hit into the map."""
        if not self.mapping or time.time() - self.pose_time > 0.5:
            return
        p, q = self.pose.position, self.pose.orientation
        for i, distance in enumerate(scan.ranges):
            if not scan.range_min <= distance <= USE_RANGE:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            x, y, z = rotate(q, distance * math.cos(angle), distance * math.sin(angle))
            if p.z + z > 1.0:  # lower hits are the ground, seen while the drone tilts
                self.map.add_hit(p.x + x, p.y + y)

    def send_velocity(self, east, north):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.twist.linear.x = east
        msg.twist.linear.y = north
        # Keep the height with a simple rule: the lower the drone, the faster up
        climb = self.altitude - self.pose.position.z
        msg.twist.linear.z = max(-0.5, min(0.5, climb))
        self.velocity_pub.publish(msg)

    def hold(self, seconds):
        """Wait. In flight, keep telling ArduPilot to stay where it is."""
        end = time.time() + seconds
        while time.time() < end:
            self.spin()
            if self.mapping:
                self.send_velocity(0.0, 0.0)

    def go_to_goal(self):
        self.get_logger().info(f'Goal: East={self.east} North={self.north}')
        goal = self.east, self.north
        self.mapping = True
        path, no_way_since = None, None
        next_plan = next_send = next_print = 0
        end = time.time() + 180
        moved_from, moved_time = None, 0.0  # to notice a drone that does not move
        look_until = time.time() + 1.0  # look around before the first move
        while self.distance_to_goal() > 0.3:
            self.spin()
            now, here = time.time(), (self.pose.position.x, self.pose.position.y)
            if now - self.scan_time > 1.0:
                raise RuntimeError('No lidar data for 1 second')
            if now - self.pose_time > 2.0:
                raise RuntimeError('No position data for 2 seconds')
            if self.state.mode != 'GUIDED':
                raise RuntimeError(f'Mode changed to {self.state.mode}')
            if moved_from is None or math.dist(here, moved_from) > 1.0:
                moved_from, moved_time = here, now
            if now - moved_time > self.stuck_time:
                raise RuntimeError(f'Stuck, {self.distance_to_goal():.1f} m from the goal')
            if now > end:
                raise RuntimeError(f'Time is up, {self.distance_to_goal():.1f} m from the goal')
            if now > next_plan and now > look_until:
                next_plan = now + 0.5
                path = self.map.find_path(here, goal)
                if path is not None:
                    no_way_since = None
                elif no_way_since is None:
                    no_way_since = now
                elif now - no_way_since > 3:
                    raise RuntimeError(
                        f'The map shows no way, {self.distance_to_goal():.1f} m from the goal')
            if now > next_send:
                next_send = now + 0.1
                if path is None:
                    self.send_velocity(0.0, 0.0)
                    continue
                target = self.map.next_point(here, path)
                if math.dist(target, goal) < 0.5:
                    target = goal
                distance = math.dist(here, target)
                speed = min(MAX_SPEED, 0.7 * self.distance_to_goal())
                speed = min(speed, max(0.5, self.nearest - 0.8))  # slower near obstacles
                share = speed / max(distance, 0.01)
                self.send_velocity(
                    (target[0] - here[0]) * share, (target[1] - here[1]) * share)
            if now > next_print:
                next_print = now + 2
                near = f'{self.nearest:.1f} m' if self.nearest < 12 else 'none'
                self.get_logger().info(
                    f'Goal {self.distance_to_goal():.1f} m, nearest obstacle {near}, '
                    f'{len(self.map.blocked)} blocked squares')
        self.send_velocity(0.0, 0.0)
        self.get_logger().info('Goal reached')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FlyWithMap()
    try:
        node.fly()
    except RuntimeError as error:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop = False
        node.get_logger().error(f'Stopped: {error}')
        if node.may_be_armed or node.state.armed:
            node.land_after_error()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
