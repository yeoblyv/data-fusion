import math

# sources for the numbers: README, Robot parameters

WHEEL_RADIUS = 0.036
# drawing says 0.235, the robot's own tf_static 0.233. run2_rotate can tell
WHEEL_BASE = 0.235
TICKS_PER_REV = 508.8
DIST_PER_TICK = 2 * math.pi * WHEEL_RADIUS / TICKS_PER_REV  # ~0.4446 mm

# base_footprint -> laser_frame, x from scripts/lidar_offset.py
LIDAR_X = -0.021
LIDAR_Y = 0.0
LIDAR_Z = 0.144
