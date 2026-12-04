#!/usr/bin/env python3
"""Slip detector: do the tracks lie? Ask the lidar.

Track odometry only knows how fast the belts turn. Push into a wall and the belts keep
turning, so the odometry (and the EKF) think the robot drives on -> the map slides,
the robot "drives into" the wall, and on a slope it even "flies" up in z.

The lidar sees the room. If the robot really moved, the room moved in the scan.
Every scan we compare the new scan with an older one (~0.3 s back) and ask:
    "The tracks say I moved dx. Did I move dx, half of it, or nothing at all?"
We try those answers (dx scaled 0 ... 1.2), move the old scan by each one, and keep the one
that lies best on top of the new scan.
    tracks say dx, lidar says ~0   -> SLIP: tell the EKF the speed is 0 (it stops drifting)
    lidar agrees with the tracks   -> pass the track speed through unchanged
    lidar can't tell (empty room)  -> trust the tracks (nothing better to do)
    climbing stairs, lidar says ~dx/2 -> partial slip: EKF gets only the real part of the speed
                                    (flat ground: only full slips; going down: no scaling)
    tilt changing (stair edge)     -> no judgement, trust the tracks
    tilted: laser hits on the floor/steps are dropped (they move WITH the robot)

Input : /track/odom (nav_msgs/Odometry, belt speed), /scan (sensor_msgs/LaserScan),
        /imu (sensor_msgs/Imu, gyro z for the turning during the window)
Output: /track/odom_checked (nav_msgs/Odometry) -> the EKF listens to this one
        /slip (std_msgs/Bool) -> true while the tracks slip
Switch it off live (to compare):  ros2 param set /slip_detector enabled false
"""
import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool

LIDAR_X = -0.04                       # lidar position on base_footprint (x, m), see the URDF
SCALES = np.linspace(0.0, 1.2, 13)    # "I moved 0 %, 10 %, ... 120 % of what the tracks say"


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class SlipDetector(Node):
    def __init__(self):
        super().__init__('slip_detector')
        p = self.declare_parameter
        self.enabled = p('enabled', True).value
        self.min_window = p('min_window', 0.2).value        # s, compare with a scan at least this old
        self.max_window = p('max_window', 1.0).value        # s, ...and at most this old
        self.min_dist = p('min_dist', 0.04).value           # m the tracks must claim before we judge
        self.slip_scale = p('slip_scale', 0.3).value        # lidar says < 30 % of the track motion -> slip
        self.min_gap = p('min_gap', 0.002).value            # m, the "no motion" fit must be clearly better
        # tilt CHANGING between the two scans (stair edge, nose going up/down): the laser plane
        # swings through the room -> the two scans can't be compared -> no judgement.
        # Steady tilt (on the stairs) is fine: the plane just slides along with the robot.
        self.max_tilt_change = math.radians(p('max_tilt_change_deg', 2.0).value)
        self.max_tilt = math.radians(p('max_tilt_deg', 35.0).value)
        self.partial = p('partial_scale', 0.8).value        # lidar says < 80 % -> scale the speed down
        self.roll = 0.0
        self.pitch = 0.0
        self.tilt = 0.0
        self.factor = 1.0        # track speed x factor -> EKF (1 = trust tracks, 0 = slipping)
        self.up_row = (0.0, 0.0)
        self.level_tilt = math.radians(5.0)
        self.factor_t = -1.0
        self.add_on_set_parameters_callback(self.on_params)

        self.dist = 0.0          # distance the tracks claim, summed over time (m)
        self.yaw = 0.0           # gyro yaw, summed over time (rad)
        self.last_odom_t = None
        self.last_imu_t = None
        self.vx = 0.0
        self.scans = deque()     # (time, points Nx2 in base frame, dist, yaw)
        self.slipping = False
        self.slip_dir = 1.0      # +1 forward / -1 backward when the slip started
        self.ok_count = 0

        self.pub_odom = self.create_publisher(Odometry, '/track/odom_checked', 10)
        self.pub_slip = self.create_publisher(Bool, '/slip', 10)
        self.create_subscription(Odometry, '/track/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'enabled':
                self.enabled = bool(prm.value)
                self.get_logger().info(f'slip detector {"ON" if self.enabled else "OFF"}')
                if not self.enabled:
                    self.set_slip(False)
        return SetParametersResult(successful=True)

    # ---------- odometry: integrate the claimed distance, pass it on (speed 0 while slipping)
    def on_odom(self, msg):
        t = stamp(msg)
        self.vx = msg.twist.twist.linear.x
        if self.last_odom_t is not None and 0.0 < t - self.last_odom_t < 0.5:
            self.dist += self.vx * (t - self.last_odom_t)
        self.last_odom_t = t
        # tracks stopped or reversed (backing off the wall) -> the old slip is over
        if self.slipping and (abs(self.vx) < 0.02 or self.vx * self.slip_dir < 0):
            self.set_slip(False)
        if self.slipping:
            k = 0.0
        elif self.factor < 1.0 and t - self.factor_t < 1.0:
            k = self.factor              # partial slip (e.g. on stairs): only part of it is real
        else:
            k = 1.0
        if k < 1.0:
            msg.twist.twist.linear.x *= k
            msg.twist.twist.linear.y *= k
            msg.twist.twist.linear.z *= k
        self.pub_odom.publish(msg)

    def on_imu(self, msg):
        t = stamp(msg)
        if self.last_imu_t is not None and 0.0 < t - self.last_imu_t < 0.5:
            self.yaw += msg.angular_velocity.z * (t - self.last_imu_t)
        self.last_imu_t = t
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.roll, self.pitch = roll, pitch
        # 3rd row of the rotation body -> world: how high a body point is above/below the lidar
        self.up_row = (2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x))
        self.tilt = max(abs(roll), abs(pitch))

    # ---------- lidar: did we really move?
    def on_scan(self, msg):
        t = stamp(msg)
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 8.0))
        r, a = r[ok][::2], a[ok][::2]                  # every 2nd beam is plenty
        lx, ly = r * np.cos(a), r * np.sin(a)
        if self.tilt > math.radians(3.0):
            # tilted: the laser plane cuts the floor / the steps close behind or ahead. Those hits
            # slide along WITH the robot -> they always say "not moving". Keep only points that
            # are not far below the lidar (walls, boxes, pillars).
            dz = self.up_row[0] * lx + self.up_row[1] * ly
            keep = dz > -0.15
            lx, ly = lx[keep], ly[keep]
        pts = np.column_stack((lx + LIDAR_X, ly))
        self.scans.append((t, pts, self.dist, self.yaw, self.roll, self.pitch))
        while self.scans and t - self.scans[0][0] > self.max_window + 0.05:
            self.scans.popleft()
        if not self.enabled or len(pts) < 30 or self.tilt > self.max_tilt:
            return

        # newest old scan that is old enough AND far enough (in claimed distance)
        old = None
        for s in reversed(self.scans):
            if t - s[0] >= self.min_window and abs(self.dist - s[2]) >= self.min_dist:
                old = s
                break
        if old is None:
            if self.slipping and abs(self.vx) < 0.02:
                self.set_slip(False)
            return
        if max(abs(self.roll - old[4]), abs(self.pitch - old[5])) > self.max_tilt_change:
            return                                     # tilt changed -> scans not comparable
        dt = t - old[0]
        dx = self.dist - old[2]
        dyaw = self.yaw - old[3]

        # move the old scan by "scale * dx" forward and dyaw around, compare with the new scan
        c, s_ = math.cos(-dyaw), math.sin(-dyaw)
        R = np.array([[c, -s_], [s_, c]])
        # point-to-LINE distance: a wall seen from a moving robot keeps the same shape, but its
        # dots slide along it -> measuring "dot to nearest dot" would favour "not moving".
        # So we measure the distance to the wall line through the old dots instead.
        tang = np.roll(old[1], -1, axis=0) - np.roll(old[1], 1, axis=0)
        tlen = np.linalg.norm(tang, axis=1)
        flat = tlen < 0.3                                   # neighbours close -> it is a surface
        nrm = np.column_stack((-tang[:, 1], tang[:, 0])) / np.maximum(tlen, 1e-9)[:, None]
        res = []
        for k in SCALES:
            pred = (old[1] - [k * dx, 0.0]) @ R.T
            nr = nrm @ R.T
            diff = pts[:, None, :] - pred[None, :, :]
            j = (diff ** 2).sum(axis=2).argmin(axis=1)       # nearest old dot
            dd = pts - pred[j]
            dist = np.where(flat[j], np.abs((dd * nr[j]).sum(axis=1)), np.linalg.norm(dd, axis=1))
            res.append(np.minimum(dist, 0.10).mean())
        res = np.array(res)
        best = int(res.argmin())
        k_best = SCALES[best]
        i_full = int(np.argmin(abs(SCALES - 1.0)))
        gap = res[i_full] - res[best]

        lidar_v = k_best * dx / dt
        track_v = dx / dt
        # climbing = tilted AND nose up in the driving direction (ROS pitch < 0 = nose up).
        # Going down, gravity helps the tracks -> no scaling there.
        climbing = self.tilt > self.level_tilt and self.pitch * dx < 0
        if gap > self.min_gap and k_best < self.partial and (
                climbing):                         # flat ground: only full slips (below)
            k_best = max(k_best, self.slip_scale)
            # partial slip: tracks claim more than the lidar sees -> pass only the real part
            if self.factor >= 1.0 or t - self.factor_t > 1.0:
                self.get_logger().info(
                    f'partial slip: tracks {track_v:+.2f} m/s, lidar {lidar_v:+.2f} m/s '
                    f'-> EKF gets x{k_best:.1f}')
            self.factor, self.factor_t = float(k_best), t
        elif gap > -1.0:
            self.factor = 1.0
        tilted = self.tilt > self.level_tilt
        if tilted:
            # on the stairs only scale the speed down, never "stopped": a stuck robot on a step
            # edge still pitches/rolls, and a wrong "0" here would freeze the EKF mid-stairs
            return
        if k_best <= self.slip_scale and gap > self.min_gap:
            self.ok_count = 0
            if not self.slipping:
                self.get_logger().warn(
                    f'SLIP: tracks say {track_v:+.2f} m/s, lidar says {lidar_v:+.2f} m/s '
                    f'-> EKF gets speed 0')
            self.slip_dir = 1.0 if dx > 0 else -1.0
            self.set_slip(True)
        elif self.slipping:
            self.ok_count += 1
            if self.ok_count >= 2:
                self.get_logger().info(
                    f'grip back: tracks {track_v:+.2f} m/s, lidar {lidar_v:+.2f} m/s')
                self.set_slip(False)

    def set_slip(self, value):
        if value != self.slipping:
            self.slipping = value
            self.ok_count = 0
        self.pub_slip.publish(Bool(data=self.slipping))


def main():
    rclpy.init()
    node = SlipDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
