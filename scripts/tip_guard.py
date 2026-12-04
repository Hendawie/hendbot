#!/usr/bin/env python3
"""Tip guard: stop 3D mapping while the robot is tipped over.

If hendbot falls off the platform or rolls over, the depth camera keeps looking at the room
from a crazy angle and the odometry is nonsense -> RTAB-Map writes tilted junk into the map.
This node watches the IMU tilt and simply pauses RTAB-Map until the robot is upright again.

    tilt (max of |roll|, |pitch|) > 45 deg            -> call /rtabmap/pause
    tilt < 20 deg for 1 s (robot back on its tracks)  -> call /rtabmap/resume

45 deg is far above the stairs (~27 deg, ~35 deg on a step edge), so normal climbing never
pauses the map. Output: /tipped (std_msgs/Bool).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from std_srvs.srv import Empty


class TipGuard(Node):
    def __init__(self):
        super().__init__('tip_guard')
        self.pause_at = math.radians(self.declare_parameter('pause_deg', 45.0).value)
        self.resume_at = math.radians(self.declare_parameter('resume_deg', 20.0).value)
        self.resume_hold = self.declare_parameter('resume_hold', 1.0).value   # s upright before resume
        self.tipped = False
        self.upright_since = None
        self.pause_cli = self.create_client(Empty, '/rtabmap/pause')
        self.resume_cli = self.create_client(Empty, '/rtabmap/resume')
        self.pub = self.create_publisher(Bool, '/tipped', 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg):
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        # upside down: pitch stays small but roll goes past 90 -> use the angle to "up" instead
        up_z = 1 - 2 * (q.x * q.x + q.y * q.y)         # world-up seen in the body z axis
        tilt = max(abs(roll), abs(pitch)) if up_z > 0 else math.pi
        now = self.get_clock().now().nanoseconds * 1e-9

        if not self.tipped and tilt > self.pause_at:
            self.tipped = True
            self.get_logger().warn(f'TIPPED ({math.degrees(tilt):.0f} deg) -> 3D map paused')
            self.call(self.pause_cli)
        elif self.tipped:
            if tilt < self.resume_at:
                if self.upright_since is None:
                    self.upright_since = now
                elif now - self.upright_since >= self.resume_hold:
                    self.tipped = False
                    self.upright_since = None
                    self.get_logger().info('upright again -> 3D map resumed')
                    self.call(self.resume_cli)
            else:
                self.upright_since = None
        self.pub.publish(Bool(data=self.tipped))

    def call(self, client):
        if client.service_is_ready():
            client.call_async(Empty.Request())
        else:
            self.get_logger().warn(f'{client.srv_name} not available (is rtabmap running?)')


def main():
    rclpy.init()
    node = TipGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
