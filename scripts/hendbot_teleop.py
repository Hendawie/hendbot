#!/usr/bin/env python3
"""Drive hendbot and move its flippers with a PS4 (DualShock 4) controller - at the same time.

Input : /joy  (sensor_msgs/Joy) from  `ros2 run joy joy_node`  (USB or Bluetooth)
        (game_controller_node sent PS4 buttons but no stick/trigger values on Hend's PC,
        so we use joy_node; its numbers depend on the pad -> all indexes are parameters.)
        /imu  (sensor_msgs/Imu) -> robot pitch, used by stair-assist
        /scan (sensor_msgs/LaserScan) -> bumper guard: slows down and stops before hitting a wall
Output: /cmd_vel              (geometry_msgs/Twist)  -> tracks
        /flipper/left/cmd_pos  (std_msgs/Float64, rad) -> left flipper angle
        /flipper/right/cmd_pos (std_msgs/Float64, rad) -> right flipper angle

PS4 layout
  Left stick  up/down      -> forward / backward   (speed ramps up smoothly, no sudden jerk)
  Left stick  left/right   -> turn
  Right stick up/down      -> flippers up (towards stowed) / down, speed follows how far you push
  D-pad up / down          -> same as right stick, fixed speed
  L1 + right stick / D-pad -> left flipper only
  R1 + right stick / D-pad -> right flipper only
  Triangle                 -> stow  (folded back, 180 deg)
  Cross                    -> flat  (0 deg, in line with the track)
  Square                   -> raise (45 deg up, for meeting a step)
  Circle                   -> down  (45 deg down, lifts the nose)
  Options                  -> STAIR ASSIST on/off: the flippers move by themselves, you only drive
                              flat ground  -> flippers up 35 deg (ready to catch the next step)
                              nose up      -> flippers flat (long footprint, no back-flip)
                              nose down    -> flippers flat (touch the lower steps, no nose-dive)
                              Any manual flipper input switches stair assist off.

Bumper guard: the lidar measures the free space in front of / behind the robot; the speed is
reduced inside 0.5 m and becomes 0 at 8 cm, so the tracks never keep spinning against a wall
(spinning tracks = the odometry thinks the robot moves = the EKF and the SLAM map get corrupted).
It is OFF while stair assist is ON (the lidar sees the stair risers as a wall).

Flipper angle: positive = down, negative = up/back (joint axis +Y in hendbot_v2.urdf.xacro).
Needs joy_node running (sim_v2.launch.py starts it); if /joy is silent for 2 s this node prints a warning.

Keyboard fallback: /cmd_vel is only published while the stick is moved (plus a smooth stop when it
is released), so teleop_twist_keyboard can still drive the robot when the stick is idle.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Joy, LaserScan
from std_msgs.msg import Float64

# PS4 (DualShock 4) layout seen by joy_node on Ubuntu 24.04 (checked with `ros2 topic echo /joy`)
#   axes   : 0 left X, 1 left Y, 2 L2, 3 right X, 4 right Y, 5 R2, 6 D-pad X, 7 D-pad Y
#   buttons: 0 Cross, 1 Circle, 2 Triangle, 3 Square, 4 L1, 5 R1, 6 L2, 7 R2,
#            8 Share, 9 Options, 10 PS, 11 L3, 12 R3
DEFAULTS = {
    'axis_linear': 1, 'axis_angular': 0, 'axis_flipper': 4, 'axis_dpad_y': 7,
    'btn_cross': 0, 'btn_circle': 1, 'btn_triangle': 2, 'btn_square': 3,
    'btn_l1': 4, 'btn_r1': 5, 'btn_options': 9,
}


class HendbotTeleop(Node):
    def __init__(self):
        super().__init__('hendbot_teleop')

        # driving
        self.max_linear = self.declare_parameter('max_linear', 0.5).value    # m/s
        self.max_angular = self.declare_parameter('max_angular', 1.5).value  # rad/s
        self.accel_linear = self.declare_parameter('accel_linear', 0.6).value    # m/s^2 (smooth start/stop)
        self.accel_angular = self.declare_parameter('accel_angular', 4.0).value  # rad/s^2
        self.deadzone = self.declare_parameter('deadzone', 0.1).value
        # flippers (must match flip_down / flip_stow in hendbot_v2.urdf.xacro)
        self.flip_down = self.declare_parameter('flip_down', math.radians(45)).value
        self.flip_stow = self.declare_parameter('flip_stow', -math.pi).value
        self.flip_rate = self.declare_parameter('flip_rate', 1.0).value      # rad/s at full stick / D-pad
        # stair assist
        self.assist_ready = self.declare_parameter('assist_ready', math.radians(-35)).value  # flippers on flat ground
        self.assist_tilt = self.declare_parameter('assist_tilt', math.radians(8)).value      # pitch that means "on stairs"
        # bumper guard (lidar)
        self.guard_on = self.declare_parameter('bumper_guard', True).value
        self.guard_stop = self.declare_parameter('guard_stop', 0.08).value   # m of free space -> speed 0
        self.guard_slow = self.declare_parameter('guard_slow', 0.50).value   # m of free space -> start slowing
        self.lidar_x = -0.04        # lidar position from the robot center (hendbot_v2.urdf.xacro)
        self.front_x = 0.435        # robot tip with flippers flat (track end + flipper)
        self.rear_x = -0.245        # rear sprocket edge
        self.half_w = 0.28          # half width incl. a little margin
        # controller layout
        m = {name: self.declare_parameter(name, value).value for name, value in DEFAULTS.items()}
        self.axis_linear, self.axis_angular = m['axis_linear'], m['axis_angular']
        self.axis_flipper, self.axis_dpad_y = m['axis_flipper'], m['axis_dpad_y']
        self.btn_l1, self.btn_r1, self.btn_options = m['btn_l1'], m['btn_r1'], m['btn_options']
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
        self.create_subscription(Imu, '/imu', self.on_imu, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.free_front = self.free_back = float('inf')

        self.flip = {'left': 0.0, 'right': 0.0}  # commanded flipper angles (rad)
        self.joy = None
        self.last_joy_time = None
        self.prev_buttons = []
        self.lin = 0.0   # current (ramped) speed commands
        self.ang = 0.0
        self.driving = False
        self.assist = False
        self.nose_up = None  # robot pitch, nose up = positive (rad); None until /imu arrives

        self.start_time = self.get_clock().now()
        self.period = 0.05  # 20 Hz
        self.create_timer(self.period, self.update)
        self.get_logger().info('hendbot_teleop ready: left stick = drive, right stick / D-pad / shapes = flippers, '
                               'Options = stair assist')

    # ---------- inputs ----------
    def on_joy(self, msg):
        # buttons react once per press (rising edge), not every message
        for button, angle in self.presets.items():
            if self.just_pressed(msg, button):
                self.set_assist(False)
                for side in self.selected_sides(msg):
                    self.flip[side] = angle
                self.send_flippers()
        if self.just_pressed(msg, self.btn_options):
            self.set_assist(not self.assist)
        self.prev_buttons = list(msg.buttons)
        self.joy = msg
        self.last_joy_time = self.get_clock().now()

    def on_imu(self, msg):
        q = msg.orientation
        # ROS pitch is positive when the nose goes DOWN, so flip the sign
        sin_pitch = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        self.nose_up = -math.asin(sin_pitch)

    def on_scan(self, msg):
        """free space in front of the robot tip and behind its tail (m)"""
        front = back = float('inf')
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                x = self.lidar_x + r * math.cos(a)
                y = r * math.sin(a)
                if abs(y) < self.half_w:
                    if x > self.front_x:
                        front = min(front, x - self.front_x)
                    elif x < self.rear_x:
                        back = min(back, self.rear_x - x)
            a += msg.angle_increment
        self.free_front, self.free_back = front, back

    def guard_limit(self, target):
        if not self.guard_on or self.assist or target == 0.0:
            return target
        free = self.free_front if target > 0 else self.free_back
        scale = min(1.0, max(0.0, (free - self.guard_stop) / (self.guard_slow - self.guard_stop)))
        if scale < 1.0:
            self.get_logger().info('bumper guard: obstacle close, slowing down', throttle_duration_sec=3.0)
        return target * scale

    # ---------- main loop ----------
    def update(self):
        # nothing from the controller for 2 s -> say why, instead of silently doing nothing
        last = self.last_joy_time or self.start_time
        if (self.get_clock().now() - last).nanoseconds > 2e9:
            self.get_logger().warn(
                'No controller data on /joy. Is joy_node running?  ->  ros2 run joy joy_node',
                throttle_duration_sec=5.0)

        # controller unplugged / Bluetooth lost / joy node stopped -> stop the robot at once
        if self.joy is None or (self.get_clock().now() - self.last_joy_time).nanoseconds > 0.5e9:
            if self.driving:
                self.lin = self.ang = 0.0
                self.cmd_pub.publish(Twist())
                self.driving = False
            return

        # --- tracks: ramp towards the stick target, so the tracks never jerk the robot ---
        target_lin = self.guard_limit(self.stick(self.axis_linear) * self.max_linear)
        target_ang = self.stick(self.axis_angular) * self.max_angular
        self.lin = self.ramp(self.lin, target_lin, self.accel_linear)
        self.ang = self.ramp(self.ang, target_ang, self.accel_angular)
        if self.lin or self.ang or target_lin or target_ang:
            cmd = Twist()
            cmd.linear.x = self.lin
            cmd.angular.z = self.ang
            self.cmd_pub.publish(cmd)
            self.driving = True
        elif self.driving:  # fully stopped -> one last zero, then stay quiet (keyboard can drive)
            self.cmd_pub.publish(Twist())
            self.driving = False

        # --- flippers: right stick (proportional) or D-pad (full speed); up = +1 on both ---
        push = self.stick(self.axis_flipper) or self.stick(self.axis_dpad_y)
        if push:
            self.set_assist(False)
            for side in self.selected_sides(self.joy):
                self.flip[side] -= push * self.flip_rate * self.period  # push up -> flippers up (negative angle)
            self.send_flippers()
        elif self.assist:
            self.stair_assist()

    def stair_assist(self):
        if self.nose_up is None:
            return
        if abs(self.nose_up) > self.assist_tilt:
            target = 0.0                 # on the stairs (up or down): flippers flat = long footprint
        else:
            target = self.assist_ready   # flat ground: flippers up, ready to catch the next step
        for side in self.flip:
            self.flip[side] = self.ramp(self.flip[side], target, self.flip_rate)
        self.send_flippers()

    # ---------- helpers ----------
    def set_assist(self, on):
        if on != self.assist:
            self.assist = on
            self.get_logger().info(f'stair assist {"ON" if on else "OFF"}')

    def ramp(self, current, target, rate):
        step = rate * self.period
        if target > current:
            return min(target, current + step)
        return max(target, current - step)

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

    def just_pressed(self, msg, button):
        was = button < len(self.prev_buttons) and self.prev_buttons[button] == 1
        return self.pressed(msg, button) and not was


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
