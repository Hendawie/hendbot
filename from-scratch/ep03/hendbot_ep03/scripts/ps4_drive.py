#!/usr/bin/env python3
# Drive the robot with a PS4 controller: /joy in, /cmd_vel out
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

MAX_SPEED = 0.5  # meters per second (turbo: 1.5)
MAX_TURN = 1.5   # radians per second (turbo: 4.0)


class PS4Drive(Node):
    def __init__(self):
        super().__init__('ps4_drive')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.last_joy = None
        self.create_timer(0.1, self.safety)  # look 10 times per second

    def on_joy(self, joy):
        self.last_joy = self.get_clock().now()
        cmd = Twist()
        cmd.linear.x = joy.axes[1] * MAX_SPEED   # left stick up/down
        cmd.angular.z = joy.axes[0] * MAX_TURN   # left stick left/right
        self.pub.publish(cmd)

    def safety(self):
        # controller silent for half a second? stop the robot
        if self.last_joy is None:
            return
        silent = (self.get_clock().now() - self.last_joy).nanoseconds / 1e9
        if silent > 0.5:
            self.pub.publish(Twist())  # all zeros = stop
            self.last_joy = None
            self.get_logger().warn('Controller lost. Robot stopped.')


rclpy.init()
rclpy.spin(PS4Drive())
