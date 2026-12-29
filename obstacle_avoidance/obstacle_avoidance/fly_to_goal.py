#!/usr/bin/env python3
"""Take off, fly to a goal and land there. ArduPilot steers around obstacles."""
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, SysStatus
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

PROXIMITY = 1 << 25  # "distance sensor works" bit in ArduPilot's status message


class FlyToGoal(Node):
    def __init__(self, name='fly_to_goal'):
        super().__init__(name)
        self.east = self.number('east', 0.0)
        self.north = self.number('north', 25.0)
        self.altitude = self.number('altitude', 3.0)
        self.stuck_time = self.number('stuck_time', 30.0)  # seconds without getting closer
        self.max_detour = self.number('max_detour', 15.0)  # metres from the straight line

        self.state = State()
        self.pose = None
        self.stop = False
        self.may_be_armed = False
        self.pose_time = 0.0
        self.scan_time = None  # when the last lidar scan arrived
        self.nearest = math.inf  # nearest obstacle in the last scan
        self.lidar_ok = False  # ArduPilot's own opinion
        signal.signal(signal.SIGINT, self.on_ctrl_c)

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self.on_pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/mavros/obstacle/send', self.on_scan, 10)
        self.create_subscription(
            SysStatus, '/mavros/sys_status', self.on_sys_status, qos_profile_sensor_data)
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.rate_client = self.create_client(StreamRate, '/mavros/set_stream_rate')

    def number(self, name, default):
        """Read a parameter. Accepts 5 as well as 5.0."""
        any_type = ParameterDescriptor(dynamic_typing=True)
        return float(self.declare_parameter(name, default, any_type).value)

    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        self.pose = msg.pose
        self.pose_time = time.time()

    def on_scan(self, msg):
        self.scan_time = time.time()
        self.nearest = min(msg.ranges)

    def on_sys_status(self, msg):
        self.lidar_ok = bool(msg.sensors_health & PROXIMITY)

    def on_ctrl_c(self, signum, frame):
        self.stop = True

    def spin(self):
        """Receive data for a moment, then check for Ctrl+C."""
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.stop:
            self.stop = False
            raise RuntimeError('Ctrl+C')

    def wait_until(self, condition, timeout, what):
        end = time.time() + timeout
        while not condition():
            if time.time() > end:
                raise RuntimeError(f'Timeout: {what}')
            self.spin()

    def hold(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.spin()

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'{client.srv_name} not available. Is MAVROS running?')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is None:
            raise RuntimeError(f'No answer from {client.srv_name}')
        return future.result()

    def set_mode(self, mode):
        self.call(self.mode_client, SetMode.Request(custom_mode=mode))
        self.wait_until(lambda: self.state.mode == mode, 5, f'mode {mode}')
        self.get_logger().info(f'Mode {mode}')

    def arm(self, timeout=90):
        """Try until ArduPilot accepts. It refuses while GPS is not ready."""
        end = time.time() + timeout
        self.get_logger().info('Waiting for ArduPilot to be ready, about 45 seconds')
        while True:
            # /mavros/state is up to a second old and an answer can get lost. So count
            # the drone as armed from the request until ArduPilot refuses.
            self.may_be_armed = True
            if self.call(self.arm_client, CommandBool.Request(value=True)).success:
                break
            self.may_be_armed = False
            if time.time() > end:
                raise RuntimeError('Arming refused. Check the ArduPilot messages')
            self.hold(2)
        self.get_logger().info('Armed')

    def takeoff(self):
        self.get_logger().info(f'Taking off to {self.altitude} m')
        request = CommandTOL.Request(altitude=float(self.altitude))
        if not self.call(self.takeoff_client, request).success:
            raise RuntimeError('Takeoff refused')
        self.wait_until(
            lambda: self.pose.position.z > self.altitude - 0.3, 30, 'takeoff')

    def distance_to_goal(self):
        p = self.pose.position
        return math.dist((p.x, p.y), (self.east, self.north))

    def detour(self, start):
        """Distance from the straight line between start and goal."""
        dx, dy = self.east - start.x, self.north - start.y
        px, py = self.pose.position.x - start.x, self.pose.position.y - start.y
        along = (px * dx + py * dy) / max(dx * dx + dy * dy, 0.01)
        along = max(0.0, min(1.0, along))
        return math.dist((px, py), (along * dx, along * dy))

    def go_to_goal(self):
        """Send the goal once and watch the flight. ArduPilot chooses the way."""
        self.get_logger().info(f'Goal: East={self.east} North={self.north}')
        start = self.pose.position
        yaw = math.atan2(self.north - start.y, self.east - start.x)
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'map'
        target.pose.position.x = self.east
        target.pose.position.y = self.north
        target.pose.position.z = self.altitude
        target.pose.orientation.z = math.sin(yaw / 2)
        target.pose.orientation.w = math.cos(yaw / 2)
        self.setpoint_pub.publish(target)

        best, best_time, next_print = math.inf, time.time(), 0
        while self.distance_to_goal() > 0.5:
            self.spin()
            now, distance = time.time(), self.distance_to_goal()
            if now - self.scan_time > 1.0:
                raise RuntimeError('No lidar data for 1 second')
            if self.state.mode != 'GUIDED':
                raise RuntimeError(f'Mode changed to {self.state.mode}')
            if distance < best - 0.5:
                best, best_time = distance, now
            if now - self.pose_time > 2.0:
                raise RuntimeError('No position data for 2 seconds')
            if self.detour(start) > self.max_detour:
                raise RuntimeError(f'Detour too long, {distance:.1f} m from the goal')
            if now - best_time > self.stuck_time:
                raise RuntimeError(f'No way found, {distance:.1f} m from the goal')
            if now > next_print:
                next_print = now + 2
                near = f'{self.nearest:.1f} m' if self.nearest < 12 else 'none'
                self.get_logger().info(f'Goal {distance:.1f} m, nearest obstacle {near}')
        self.get_logger().info('Goal reached')

    def land(self):
        self.set_mode('LAND')
        self.wait_until(lambda: not self.state.armed, 120, 'landing')
        self.may_be_armed = False
        self.get_logger().info('Landed and disarmed')

    def land_after_error(self):
        """Something went wrong: keep asking for LAND until the drone is down."""
        for _ in range(5):
            try:
                self.land()
                return
            except RuntimeError as error:
                self.get_logger().error(f'LAND failed: {error}. Trying again')
        self.get_logger().fatal('Could not land. Take over with MAVProxy: mode LAND')

    def fly(self):
        self.wait_until(lambda: self.state.connected, 30, 'MAVROS connection')
        self.call(self.rate_client, StreamRate.Request(message_rate=10, on_off=True))
        self.wait_until(lambda: self.pose is not None, 60, 'position data')
        self.wait_until(lambda: self.scan_time is not None, 30, 'lidar data')
        self.wait_until(lambda: self.lidar_ok, 30, 'lidar data in ArduPilot')
        self.set_mode('GUIDED')
        self.arm()
        self.takeoff()
        self.go_to_goal()
        self.hold(2)
        self.land()


def main():
    # Keep ROS2 running after Ctrl+C, so the node can still send the LAND command
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FlyToGoal()
    try:
        node.fly()
    except RuntimeError as error:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C must not stop LAND
        node.stop = False
        node.get_logger().error(f'Stopped: {error}')
        if node.may_be_armed or node.state.armed:
            node.land_after_error()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
