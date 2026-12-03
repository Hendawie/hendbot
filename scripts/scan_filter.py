#!/usr/bin/env python3
"""Pass /scan to SLAM only while the robot is level.

The lidar is fixed to the robot. When the nose goes up or down (pushing a wall, flippers down,
stairs), the laser plane tilts and hits the floor or the ceiling - SLAM would draw those hits
as fake walls. So: robot level -> /scan is copied to /scan_level; robot tilted -> dropped.

Input : /scan (sensor_msgs/LaserScan), /imu (sensor_msgs/Imu, roll + pitch)
Output: /scan_level (sensor_msgs/LaserScan)  -> slam_toolbox listens to this one
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.max_tilt = math.radians(self.declare_parameter('max_tilt_deg', 4.0).value)
        self.tilt = None
        self.dropped = 0
        self.pub = self.create_publisher(LaserScan, '/scan_level', qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_imu(self, msg):
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.tilt = max(abs(roll), abs(pitch))

    def on_scan(self, msg):
        if self.tilt is None or self.tilt > self.max_tilt:
            self.dropped += 1
            if self.dropped % 20 == 1:
                self.get_logger().info('robot tilted -> lidar scans not used for the map', throttle_duration_sec=5.0)
            return
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
