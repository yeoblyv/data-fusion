"""Create 3 and LiDAR parameters. Sources are in the README (Robot parameters)."""

import math

WHEEL_RADIUS = 0.036  # m
# wheel centre to centre from the iRobot drawing. the robot's own tf_static puts the
# wheels at y = +-0.1165 (0.233 m), run2_rotate can show which one fits better
WHEEL_BASE = 0.235  # m
TICKS_PER_REV = 508.8
DIST_PER_TICK = 2 * math.pi * WHEEL_RADIUS / TICKS_PER_REV  # about 0.4446 mm

# base_footprint -> laser_frame, x measured with scripts/lidar_offset.py
LIDAR_X = -0.021  # m
LIDAR_Y = 0.0
LIDAR_Z = 0.144
