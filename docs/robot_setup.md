# Two ways to run: on the robot and offline

The project runs in two modes:

| Mode | Where | Needs | Data comes from |
|---|---|---|---|
| Robot | the robot's Raspberry Pi | Ubuntu 24.04, ROS 2 Jazzy | live ROS topics |
| Offline | any PC (Linux, macOS, Windows) | Python 3.12+, no ROS | the recorded bags in `data/bags/` |

Both use the same topic names and frames, because the bags were recorded on the robot:
namespace `/robot_4`, LiDAR in `laser_frame`, robot in `base_footprint`. So code written
offline against the bags sees the same data as on the robot.

## One code base for both

```text
                  dfa/  plain Python + numpy, no ROS imports
                  robot.py, and later odometry, the filter, the map
                    ^                               ^
     offline, any PC                         robot, ROS 2
     dfa/bags.py + dfa/replay.py             ros/ node: ROS callbacks
     bag -> messages in time order           call the same functions
```

Rules that keep it working:

- `dfa/` never imports `rclpy` or ROS messages. Its functions take numbers and numpy arrays,
  not a ROS message and not a `Run`. The ROS node only takes the fields out of a message and
  passes them on.
- Time comes only from the message stamps, and the code only uses time differences. Offline
  `t` starts at 0, on the robot it is the clock time, and that must not matter.
- Offline, feed the code with `dfa.replay.events`, which gives the messages in the order a
  node on the robot gets them.

How `dfa` gets found: offline `pip install -r requirements.txt` installs it into the venv.
On the robot `scripts/env.sh` adds the repository to `PYTHONPATH`, because `ros2` runs with
the system Python and wouldn't see a venv. Don't `pip install` numpy on the Pi: ROS 2 Jazzy
is built on Ubuntu's numpy 1.26 and a newer one can break it. `dfa/bags.py` and
`dfa/replay.py` need `mcap` and are only for offline work.

## Offline mode (any PC)

No ROS needed. The bags are read with Python libraries (`mcap`), see
[reading_bags.md](reading_bags.md). Setup in short:

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## Robot mode (on the Pi)

### Settings

| Setting | Value | Where it is set |
|---|---|---|
| `ROS_DOMAIN_ID` | 4 | `scripts/env.sh` |
| Namespace | `/robot_4` | `scripts/env.sh`, on the Create 3 web page |
| RMW | `rmw_cyclonedds_cpp` | `scripts/env.sh`, has to match the Create 3 |
| LiDAR | RPLIDAR A1M8 on `/dev/ttyUSB0`, 115200 baud, frame `laser_frame` | `robot.launch.py` |
| LiDAR mount | `base_footprint` -> `laser_frame`: x = -0.021 m, z = 0.144 m, no rotation | `dfa/robot.py`, read by `robot.launch.py` |

The LiDAR on this robot faces forward, so the mount transform has no 180 deg turn.

If the domain or the namespace is different on the robot, set it before sourcing:
`ROS_DOMAIN_ID=5 source scripts/env.sh`.

### First time on the Pi

```bash
git clone https://github.com/yeoblyv/data-fusion.git
cd data-fusion
source scripts/env.sh
sudo rosdep init                 # only if rosdep was never set up on this Pi
rosdep update
rosdep install --from-paths ros/src --ignore-src -y
cd ros && colcon build --symlink-install && cd ..
source scripts/env.sh
```

`rosdep install` puts in `rplidar_ros`, `tf2_ros` and Cyclone DDS if they are missing.

### Every session

```bash
cd data-fusion
source scripts/env.sh
ros2 launch dfa_bringup robot.launch.py
```

This starts the LiDAR driver and the transform from the robot to the LiDAR, both inside
`/robot_4`. Building the map on the robot comes later.

Only one program can open the LiDAR's serial port. If the course's `sensors_launch.py`
(package `create3_lidar_slam`) is still running on the Pi, stop it first.

### Check that it works

In a second terminal, after `source scripts/env.sh`:

```bash
ros2 topic list                  # /robot_4/scan, /robot_4/odom, /robot_4/wheel_ticks, ...
ros2 topic hz /robot_4/scan      # about 7.5 Hz
ros2 run tf2_ros tf2_echo base_footprint laser_frame --ros-args -r /tf:=/robot_4/tf -r /tf_static:=/robot_4/tf_static
```

`tf2_echo` should print a translation of `[-0.021, 0.000, 0.144]` and no rotation.

If `ros2 topic list` doesn't show the robot's topics, the domain doesn't match the robot. If
it shows them but `ros2 topic echo` gets no data, the RMW doesn't match. Both are on the
Create 3 web page.
