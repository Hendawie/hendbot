#!/usr/bin/env python3
"""Drive hendbot and move its flippers with a PS4 (DualShock 4) controller - at the same time.

Input : /joy  (sensor_msgs/Joy) from  `ros2 run joy joy_node`
        (game_controller_node sent PS4 buttons but no stick/trigger values on Hend's PC,
        so we use joy_node; its numbers depend on the pad -> all indexes are parameters.)
Output: /cmd_vel              (geometry_msgs/Twist)  -> tracks
        /flipper/left/cmd_pos  (std_msgs/Float64, rad) -> left flipper angle
        /flipper/right/cmd_pos (std_msgs/Float64, rad) -> right flipper angle

PS4 layout
  Left stick  up/down     -> forward / backward
  Left stick  left/right  -> turn
  D-pad up / down         -> both flippers up (towards stowed) / down, while held
  L1 + D-pad              -> left flipper only
  R1 + D-pad              -> right flipper only
  Triangle                -> stow  (folded back, 180 deg)
  Cross                   -> flat  (0 deg, in line with the track)
  Square                  -> raise (45 deg up, for meeting a step)
  Circle                  -> down  (35 deg down, lifts the nose)

Flipper angle: positive = down, negative = up/back (joint axis +Y in hendbot_v2.urdf.xacro).

Keyboard fallback: /cmd_vel is only published while the stick is moved (plus one zero when it
is released), so teleop_twist_keyboard can still drive the robot when the stick is idle.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

# PS4 (DualShock 4) layout seen by joy_node on Ubuntu 24.04 (checked with `ros2 topic echo /joy`)
#   axes   : 0 left X, 1 left Y, 2 L2, 3 right X, 4 right Y, 5 R2, 6 D-pad X, 7 D-pad Y
#   buttons: 0 Cross, 1 Circle, 2 Triangle, 3 Square, 4 L1, 5 R1, 6 L2, 7 R2,
#            8 Share, 9 Options, 10 PS, 11 L3, 12 R3
DEFAULTS = {
    'axis_linear': 1, 'axis_angular': 0, 'axis_dpad_y': 7,
    'btn_cross': 0, 'btn_circle': 1, 'btn_triangle': 2, 'btn_square': 3,
    'btn_l1': 4, 'btn_r1': 5,
}


class HendbotTeleop(Node):
    def __init__(self):
        super().__init__('hendbot_teleop')

        # driving
        self.max_linear = self.declare_parameter('max_linear', 0.6).value    # m/s
        self.max_angular = self.declare_parameter('max_angular', 1.5).value  # rad/s
        self.deadzone = self.declare_parameter('deadzone', 0.1).value
        # flippers (must match flip_down / flip_stow in hendbot_v2.urdf.xacro)
        self.flip_down = self.declare_parameter('flip_down', math.radians(35)).value
        self.flip_stow = self.declare_parameter('flip_stow', -math.pi).value
        self.flip_rate = self.declare_parameter('flip_rate', 1.0).value      # rad/s while D-pad held
        # controller layout
        m = {name: self.declare_parameter(name, value).value for name, value in DEFAULTS.items()}
        self.axis_linear, self.axis_angular, self.axis_dpad_y = (
            m['axis_linear'], m['axis_angular'], m['axis_dpad_y'])
        self.btn_l1, self.btn_r1 = m['btn_l1'], m['btn_r1']
        self.presets = {
            m['btn_triangle']: self.flip_stow,
            m['btn_cross']: 0.0,
            m['btn_square']: math.radians(-45),
            m['btn_circle']: self.flip_down,
        }

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.flip_pub = {side: self.create_publisher(Float64, f'/flipper/{side}/cmd_pos', 10)
                         for side in ('left', 'right')}
        self.create_subscription(Joy, '/joy', self.on_joy, 10)

        self.flip = {'left': 0.0, 'right': 0.0}  # commanded flipper angles (rad)
        self.joy = None
        self.last_joy_time = None
        self.prev_buttons = []
        self.driving = False

        self.period = 0.05  # 20 Hz
        self.create_timer(self.period, self.update)
        self.get_logger().info('hendbot_teleop ready: left stick = drive, D-pad / shapes = flippers')

    def on_joy(self, msg):
        # presets react once per press (rising edge), not every message
        for button, angle in self.presets.items():
            if self.pressed(msg, button) and not self.pressed_prev(button):
                for side in self.selected_sides(msg):
                    self.flip[side] = angle
                self.send_flippers()
        self.prev_buttons = list(msg.buttons)
        self.joy = msg
        self.last_joy_time = self.get_clock().now()

    def update(self):
        # controller unplugged / joy node stopped -> stop the robot
        if self.joy is None or (self.get_clock().now() - self.last_joy_time).nanoseconds > 0.5e9:
            if self.driving:
                self.cmd_pub.publish(Twist())
                self.driving = False
            return

        # --- tracks ---
        linear = self.stick(self.axis_linear)
        angular = self.stick(self.axis_angular)
        if linear or angular:
            cmd = Twist()
            cmd.linear.x = linear * self.max_linear
            cmd.angular.z = angular * self.max_angular
            self.cmd_pub.publish(cmd)
            self.driving = True
        elif self.driving:  # stick released -> one stop command, then stay quiet
            self.cmd_pub.publish(Twist())
            self.driving = False

        # --- flippers (D-pad held; joy_node reports the D-pad as an axis: up = +1, down = -1) ---
        dpad = self.stick(self.axis_dpad_y)
        direction = -1 if dpad > 0 else (+1 if dpad < 0 else 0)  # D-pad up -> flippers up (negative angle)
        if direction:
            for side in self.selected_sides(self.joy):
                self.flip[side] += direction * self.flip_rate * self.period
            self.send_flippers()

    def send_flippers(self):
        for side, pub in self.flip_pub.items():
            self.flip[side] = min(max(self.flip[side], self.flip_stow), self.flip_down)  # keep inside limits
            pub.publish(Float64(data=self.flip[side]))

    def selected_sides(self, msg):
        left, right = self.pressed(msg, self.btn_l1), self.pressed(msg, self.btn_r1)
        if left and not right:
            return ['left']
        if right and not left:
            return ['right']
        return ['left', 'right']

    def stick(self, axis):
        value = self.joy.axes[axis] if axis < len(self.joy.axes) else 0.0
        return 0.0 if abs(value) < self.deadzone else value

    @staticmethod
    def pressed(msg, button):
        return button < len(msg.buttons) and msg.buttons[button] == 1

    def pressed_prev(self, button):
        return button < len(self.prev_buttons) and self.prev_buttons[button] == 1


def main():
    rclpy.init()
    node = HendbotTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
