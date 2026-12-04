# MasterSSE-DFA-Project

Data Fusion Architectures (DFA) practical: localization of an iRobot Create 3 with a 2D LiDAR
(ROS 2 Jazzy), by fusing wheel-encoder odometry with LiDAR measurements (EKF / particle filter).

This repository holds the recorded data and helper scripts.

```text
data/bags/    recorded runs, one folder per run (.mcap + metadata.yaml)
dfa/          Python code without ROS, used offline and on the robot: robot.py has the robot
              constants, bags.py reads a run into numpy arrays, replay.py goes through it in
              time order
docs/         guides: reading_bags.md (bags in Python), robot_setup.md (ROS on the robot)
ros/          ROS 2 workspace for the robot: dfa_bringup starts the LiDAR and its transform
scripts/      env.sh sets up ROS on the robot, lidar_offset.py measures the LiDAR mount
tests/        pytest checks for dfa/
```

The project runs in two modes: on the robot with ROS 2 Jazzy (live topics), and offline on any
PC with plain Python (the recorded bags, no ROS). The logic lives in `dfa/` and never imports
ROS, the ROS node on the robot only passes message fields into it. How to set up each mode and
the rules for shared code: [docs/robot_setup.md](docs/robot_setup.md).

## Quick start

Offline mode, Python 3.12 or newer, no ROS needed:

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest
```

```python
from dfa.bags import load_run, list_runs
from dfa import robot

run = load_run('run3_loop_a')
run.ticks.t, run.ticks.left, run.ticks.right   # wheel encoders
run.imu.gyro[:, 2]                             # turn rate from the IMU [rad/s]
run.odom.x, run.odom.y, run.odom.yaw           # Create 3's own odometry, for comparison
run.scans.ranges, run.scans.angles             # (N, 720) ranges [m], inf = no return
robot.DIST_PER_TICK, robot.WHEEL_BASE
```

Every stream has its own time array `t` in seconds since the start of the bag (sensor header
stamp where the message has one). Streams have different rates, so match them by `t`, e.g.
`np.interp(run.ticks.t, run.imu.t, run.imu.gyro[:, 2])`. To feed a filter the way it gets the
data on the robot, use `dfa.replay.events(run)`.

Step-by-step guide with more examples: [docs/reading_bags.md](docs/reading_bags.md).

## Data: `data/bags/`

Five ROS 2 bags (MCAP), recorded on the robot's Raspberry Pi on 2026-11-27 while the robot was
driven by teleop (`teleop_twist_keyboard`). Namespace `robot_4`.

| Run | Duration | What was done |
|---|---|---|
| `run0_static` | 104.7 s | Robot standing still on the start mark: sensor noise (LiDAR R, IMU/encoder bias) |
| `run1_straight` | 74.9 s | Straight ahead towards the table-side wall (distance not measured), ~180° turn, back to start. Distance driven can be taken from the LiDAR range to the wall ahead. |
| `run2_rotate` | 91.8 s | Rotating in place: 2 turns left, 2 turns right (wheel base / heading calibration) |
| `run3_loop_a` | 183.9 s | Main dataset: counterclockwise loop through the arena, 2-3 laps, back to start |
| `run4_free` | 136.5 s | Free route / figure-eight around the obstacles, back to start |

Topics in every bag (rates as recorded):

| Topic | Type | Rate |
|---|---|---|
| `/robot_4/scan` | `sensor_msgs/LaserScan` (720 rays, 0.5°, 0.15-12 m, frame `laser_frame`) | ~7.4 Hz |
| `/robot_4/wheel_ticks` | `irobot_create_msgs/WheelTicks` | 31.2 Hz |
| `/robot_4/wheel_status` | `irobot_create_msgs/WheelStatus` | 31.2 Hz |
| `/robot_4/imu` | `sensor_msgs/Imu` | ~32 Hz |
| `/robot_4/mouse` | `irobot_create_msgs/Mouse` (optical floor sensor) | 31.2 Hz |
| `/robot_4/odom` | `nav_msgs/Odometry` (Create 3's own fused odometry, for comparison) | 20 Hz |
| `/robot_4/tf`, `/robot_4/tf_static` | TF (`odom → base_footprint`, `base_footprint → laser_frame`) | 20 Hz / 2 msgs |
| `/robot_4/cmd_vel` | `geometry_msgs/Twist` (teleop commands, not in run0) | varies |
| `/robot_4/slip_status` | `irobot_create_msgs/SlipStatus` | 1 Hz |

Note: wheel ticks and IMU publish at about half / one third of the rates in the iRobot docs
(62.5 / 100 Hz). This is consistent in every bag, so it is the robot's setting, not data loss.
Wheel ticks are cumulative counters, so no distance is lost between messages.

Inspect a bag (ROS 2): `ros2 bag info data/bags/run3_loop_a`. Without ROS, the `.mcap` files can
be read in Python with the `mcap` + `mcap-ros2-support` packages, or opened in Foxglove.

## Robot parameters

| Parameter | Value | Source |
|---|---|---|
| Wheel radius | 0.036 m (Ø 72.0 mm) | iRobot drawing |
| Wheel base (wheel centre to centre) | 0.235 m | iRobot drawing |
| Encoder | 508.8 ticks per wheel revolution | iRobot odometry docs |
| Distance per tick | 0.4446 mm | derived |
| Robot length (incl. bumper) | 341.9 mm, axle → back ≈ 165 mm | iRobot drawing |
| LiDAR mount (`base_footprint → laser_frame`) | x = −0.021 m, y = 0, z = 0.144 m, no rotation | measured, see below |

The same values are in `dfa/robot.py`.

The LiDAR x offset was measured against a wall with `lidar_offset.py`, at two distances
(0.165 m and 0.219 m from wall to axle). Both gave x ≈ −0.0205 m, so the static TF in
`create3_lidar_slam/launch/sensors_launch.py` was changed from −0.027 to −0.021 before recording.
The 165 mm axle-to-back value is read from the drawing (about ±3 mm).

Sources: [Create 3 mechanical](https://iroboteducation.github.io/create3_docs/hw/mechanical),
[Create 3 odometry API](https://iroboteducation.github.io/create3_docs/api/odometry).

## Arena and coordinate frame

Walled arena with wooden crate groups and one loose block as landmarks.

- Origin: inside corner where the left wall meets the table-side wall (seen from the camera side).
- +x along the table-side wall to the right, +y along the left wall away from the table side.
- Start mark: x = 1.00 m, y = TODO, θ = −90° (robot facing the table side), about 0.5 m in front
  of the crate group behind it.

TODO (fill in from the lab notes):
- [ ] Start pose y
- [ ] End pose offset per run (Δx, Δy, Δθ)
- [ ] Landmark positions: crate group corners, loose block, wall inside corners
- [ ] Photo of the arena from above

## Scripts

- `scripts/lidar_offset.py`: run on the robot with the back towards a wall. Fits lines to the
  scan in front/left/back/right sectors and computes the LiDAR x offset:
  `python3 scripts/lidar_offset.py --axle-to-wall 0.165`
