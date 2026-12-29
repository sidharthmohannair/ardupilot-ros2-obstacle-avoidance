#!/usr/bin/env python3
"""Watch fly_with_map. If it stops sending commands in flight, land the drone."""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from rclpy.node import Node

SILENCE = 2.0  # seconds without a command


class LandIfSilent(Node):
    def __init__(self):
        super().__init__('land_if_silent')
        self.state = State()
        self.last_command = None  # None: fly_with_map is not flying
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', self.on_command, 10)
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.create_timer(0.5, self.check)

    def on_state(self, msg):
        self.state = msg

    def on_command(self, msg):
        self.last_command = time.time()

    def check(self):
        if self.last_command is None:
            return
        if not self.state.armed or self.state.mode != 'GUIDED':
            self.last_command = None  # landed, or somebody else has taken over
        elif time.time() - self.last_command > SILENCE:
            self.get_logger().error('No commands from fly_with_map. Asking for LAND')
            self.mode_client.call_async(SetMode.Request(custom_mode='LAND'))


def main():
    rclpy.init()
    node = LandIfSilent()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
