#!/usr/bin/env python3
"""Spin the sprockets, road wheels and flipper pulleys so the tracks LOOK like they move.

Gazebo simulates each track as a moving surface (TrackController), so nothing actually
rotates. TrackedVehicle tells every track how fast its belt moves (m/s) on
  /model/hendbot/link/<side>_track/track_cmd_vel
This node turns belt speed into wheel speed:  omega (rad/s) = v (m/s) / r (m)
and sends it to the Gazebo JointControllers of each wheel group.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

# wheel groups and the radius the belt runs on (must match hendbot_v2.urdf.xacro)
GROUPS = {
    'big': 0.065,    # sprockets + flipper big pulley (sprocket_r)
    'road': 0.028,   # road wheels
    'small': 0.035,  # flipper small pulley (flip_small_r)
}


class TrackWheels(Node):
    def __init__(self):
        super().__init__('track_wheels')
        for side in ('left', 'right'):
            pubs = {g: self.create_publisher(Float64, f'/wheels/{side}/{g}/cmd_vel', 10)
                    for g in GROUPS}
            self.create_subscription(
                Float64, f'/model/hendbot/link/{side}_track/track_cmd_vel',
                lambda msg, p=pubs: self.on_belt_speed(msg, p), 10)
        self.get_logger().info('Spinning track wheels from belt speed')

    def on_belt_speed(self, msg, pubs):
        for group, radius in GROUPS.items():
            pubs[group].publish(Float64(data=msg.data / radius))


def main():
    rclpy.init()
    node = TrackWheels()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
