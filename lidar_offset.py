#!/usr/bin/env python3
"""Measure where the LiDAR sits on the Create 3, using a wall.

Setup: put the robot with its BACK flat against a straight wall and keep it still.
Run on the Pi (ROS 2 sourced):

    python3 lidar_offset.py                         # topic /robot_4/scan, 50 scans
    python3 lidar_offset.py --axle-to-wall 0.133    # also compute the lidar x offset

For each direction (front / left / back / right in the LiDAR frame, 0 rad = LiDAR front)
it fits a straight line through the wall points in a +-20 deg sector (total least squares)
and prints:
  dist  = perpendicular distance from the LiDAR centre to that wall [m]
  angle = direction of the wall normal in the LiDAR frame [deg]
          (back wall square to the robot and LiDAR not rotated -> about +-180 deg)

Conventions follow IntroSSE-Group4/src/bug2_create3/bug2_create3/lidar.py:
ray i is at angle_min + i * angle_increment, 0 = front, angles in radians.
"""
import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SECTORS = {'front': 0.0, 'left': math.pi / 2, 'back': math.pi, 'right': -math.pi / 2}
HALF_WIDTH = math.radians(20)


def wall_fit(ranges, angle_min, angle_increment, range_min, range_max, center):
    """Fit a line to the valid points within center +- HALF_WIDTH.

    Returns (distance, normal_angle, n_points) or None if too few points.
    """
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(r)) * angle_increment
    # angle relative to the sector centre, wrapped to -pi..pi (handles the +-180 deg seam)
    rel = np.arctan2(np.sin(angles - center), np.cos(angles - center))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max) & (np.abs(rel) <= HALF_WIDTH)
    if ok.sum() < 10:
        return None
    x, y = r[ok] * np.cos(angles[ok]), r[ok] * np.sin(angles[ok])
    pts = np.column_stack([x, y])
    mean = pts.mean(axis=0)
    # total least squares: the line direction is the main axis, the normal the smallest one
    _, _, vt = np.linalg.svd(pts - mean)
    normal = vt[1]
    dist = float(normal @ mean)
    if dist < 0:                      # point the normal from the LiDAR towards the wall
        normal, dist = -normal, -dist
    return dist, math.atan2(normal[1], normal[0]), int(ok.sum())


class Collector(Node):
    def __init__(self, topic, n_scans):
        super().__init__('lidar_offset')
        self.n_scans = n_scans
        self.results = {name: [] for name in SECTORS}
        self.count = 0
        self.info = None
        self.create_subscription(LaserScan, topic, self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'Listening on {topic}, collecting {n_scans} scans...')

    def on_scan(self, msg):
        if self.count >= self.n_scans:
            return
        if self.info is None:
            self.info = (msg.header.frame_id, msg.angle_min, msg.angle_max,
                         msg.angle_increment, len(msg.ranges), msg.range_min, msg.range_max)
        for name, center in SECTORS.items():
            fit = wall_fit(msg.ranges, msg.angle_min, msg.angle_increment,
                           msg.range_min, msg.range_max, center)
            if fit is not None:
                self.results[name].append(fit)
        self.count += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--topic', default='/robot_4/scan')
    parser.add_argument('--scans', type=int, default=50)
    parser.add_argument('--axle-to-wall', type=float, default=None,
                        help='measured distance [m] from the wall to the wheel axle '
                             '(robot centre / base_footprint) along the robot x axis')
    args = parser.parse_args()

    rclpy.init()
    node = Collector(args.topic, args.scans)
    try:
        while rclpy.ok() and node.count < args.scans:
            rclpy.spin_once(node, timeout_sec=1.0)
            if node.count == 0:
                node.get_logger().info('No scan yet... (check topic name / namespace)',
                                       throttle_duration_sec=3.0)
    except KeyboardInterrupt:
        pass

    if node.info is None:
        print('No scans received.')
        return
    frame, amin, amax, inc, n, rmin, rmax = node.info
    print(f'\nframe_id={frame}  rays={n}  angle_min={math.degrees(amin):.1f} deg  '
          f'angle_max={math.degrees(amax):.1f} deg  increment={math.degrees(inc):.3f} deg  '
          f'range={rmin:.2f}..{rmax:.2f} m  scans used={node.count}\n')
    print(f'{"sector":<7}{"dist [m]":>10}{"std [mm]":>10}{"normal [deg]":>14}{"std [deg]":>11}'
          f'{"points":>8}')
    summary = {}
    for name in SECTORS:
        fits = node.results[name]
        if not fits:
            print(f'{name:<7}{"no wall":>10}')
            if name == 'back':
                print(f'        (wall closer than range_min={rmin:.2f} m? Move the robot '
                      '0.3-0.5 m from the wall and use --axle-to-wall.)')
            continue
        d = np.array([f[0] for f in fits])
        a = np.array([f[1] for f in fits])
        # circular mean for the angle (back wall sits around the +-180 deg seam)
        a_mean = math.atan2(np.sin(a).mean(), np.cos(a).mean())
        a_std = np.degrees(np.std(np.arctan2(np.sin(a - a_mean), np.cos(a - a_mean))))
        summary[name] = (d.mean(), a_mean, d.std() * 1000, a_std)
        print(f'{name:<7}{d.mean():>10.4f}{d.std() * 1000:>10.1f}{math.degrees(a_mean):>14.1f}'
              f'{a_std:>11.2f}{int(np.mean([f[2] for f in fits])):>8}')

    # Only trust straight, steady walls: a noisy fit (clutter, robot parts, a corner) can give
    # a line that passes close to the LiDAR and looks like a very near wall.
    reliable = {k: v for k, v in summary.items() if v[2] < 5.0 and v[3] < 2.0}
    for name in summary:
        if name not in reliable:
            print(f'  ({name}: noisy fit, std {summary[name][2]:.1f} mm / {summary[name][3]:.1f} deg'
                  ' -> not a straight wall, ignored)')
    closest = min(reliable, key=lambda k: reliable[k][0]) if reliable else None
    if closest:
        d, a = reliable[closest][:2]
        print(f'\nClosest wall: "{closest}" sector, {d:.4f} m at {math.degrees(a):.1f} deg.')
        if closest != 'back':
            print('  -> The wall behind the robot is NOT in the LiDAR "back" sector: the LiDAR '
                  'is probably mounted rotated. Use this sector as the robot back.')
        yaw = math.degrees(math.atan2(math.sin(a - math.pi), math.cos(a - math.pi)))
        print(f'  LiDAR yaw relative to the wall normal: {yaw:+.1f} deg '
              '(~0 if the robot is square to the wall and the LiDAR is not rotated).')
        if args.axle_to_wall is not None:
            x_lidar = -args.axle_to_wall + d
            print(f'\nLiDAR x offset in base_footprint: x = -{args.axle_to_wall:.4f} + {d:.4f} '
                  f'= {x_lidar:+.4f} m  ({"behind" if x_lidar < 0 else "in front of"} the axle)')
        else:
            print('\nTo get the x offset: measure wall -> wheel axle (centre of the wheel hub) '
                  'and rerun with --axle-to-wall <metres>.  x_lidar = -axle_to_wall + dist.')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
