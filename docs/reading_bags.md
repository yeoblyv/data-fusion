# How to read the bags in Python

A bag is a recording of the messages the robot sent while we drove it: wheel encoders, IMU,
LiDAR scans and so on. Ours are in `data/bags/`, one folder per run, saved as `.mcap` files.

You don't need ROS to read them. Everything below works on Linux, macOS and Windows.

## 1. Setup (once)

Open a terminal in the repository folder and run:

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest                 # all tests should pass
```

Next time you only need the `activate` line.

`requirements.txt` also installs our own `dfa` package (the `-e .` line), so your scripts and
notebooks can be in any folder, as long as the venv is active.

## 2. Load a run

```python
from dfa.bags import list_runs, load_run

print(list_runs())
# ['run0_static', 'run1_straight', 'run2_rotate', 'run3_loop_a', 'run4_free']

run = load_run('run3_loop_a')
```

That's it. `run` now holds all the data of that recording as numpy arrays. Loading takes less
than a second.

What each run is (static, straight, rotate, loop, free) is described in the README.

## 3. What is inside a run

Each sensor has its own group of arrays:

| Field | Arrays | Unit / meaning |
|---|---|---|
| `run.ticks` | `t`, `left`, `right` | encoder ticks of each wheel |
| `run.imu` | `t`, `gyro`, `accel`, `yaw` | `gyro` is (N, 3) in rad/s, `accel` is (N, 3) in m/s^2 |
| `run.odom` | `t`, `x`, `y`, `yaw`, `v`, `w` | Create 3's own odometry: m, rad, m/s, rad/s |
| `run.scans` | `t`, `ranges`, `angles` | `ranges` is (N, 720) in m, `angles` is (720,) in rad |
| `run.mouse` | `t`, `x`, `y`, `squal` | optical floor sensor, m |
| `run.cmd_vel` | `t`, `v`, `w` | what we sent with the keyboard, m/s and rad/s |
| `run.slip` | `t`, `slipping` | True when the robot thinks a wheel slips |

A few things to know:

- `t` is time in seconds since the start of the recording. Every sensor has its own `t`,
  because they send at different rates (ticks about 31 per second, scans about 7.5).
- `ticks.left` and `ticks.right` are counters that started when the robot was switched on.
  They are not 0 at the start of a run, so always subtract the first value.
- In `scans.ranges`, `inf` means the LiDAR got no echo for that ray (too far or too close).
- Ray `i` of a scan points at `scans.angles[i]`. 0 is straight ahead, positive is to the left.
- `odom` is the robot's own estimate in its own frame. It does not start at 0 and it is not
  the arena frame. Use it to compare with our filter, not as ground truth.

Robot constants (wheel radius, wheel base, ticks per revolution, LiDAR position) are in
`dfa/robot.py`:

```python
from dfa import robot

print(robot.DIST_PER_TICK)   # metres per encoder tick, about 0.000445
print(robot.WHEEL_BASE)      # 0.235
```

## 4. Examples

All examples use `numpy`:

```python
import numpy as np
```

### Look at the numbers

```python
print(run.ticks.left[:3])        # [7029 7029 7029]
print(run.ticks.t[-1])           # 183.9... -> the run is about 184 s long
print(run.scans.ranges.shape)    # (1374, 720) -> 1374 scans, 720 rays each
```

### Distance driven by each wheel

```python
run = load_run('run1_straight')

d_left = (run.ticks.left - run.ticks.left[0]) * robot.DIST_PER_TICK
d_right = (run.ticks.right - run.ticks.right[0]) * robot.DIST_PER_TICK
print(d_left[-1], d_right[-1])   # about 3.19 and 3.94 m
```

The right wheel went about 0.75 m more. That fits the 180 deg left turn in this run: turning
in place, the wheels drive in opposite directions, and a half turn adds
`pi * WHEEL_BASE = 0.74 m` between them.

### Match two sensors in time

The sensors don't send at the same moments. To get the gyro value at the moment of each
encoder message, interpolate:

```python
gyro_z = np.interp(run.ticks.t, run.imu.t, run.imu.gyro[:, 2])
# gyro_z[i] now belongs to the same moment as run.ticks.left[i]
```

The same works for any pair, e.g. odometry at the time of each scan:

```python
odom_x_at_scan = np.interp(run.scans.t, run.odom.t, run.odom.x)
```

For angles use `np.unwrap` first, otherwise the jump from +pi to -pi gets interpolated wrong:

```python
yaw = np.unwrap(run.odom.yaw)
odom_yaw_at_scan = np.interp(run.scans.t, run.odom.t, yaw)
```

### Turn a scan into points

```python
i = 100                              # scan number
r = run.scans.ranges[i]
ok = np.isfinite(r)                  # drop rays without an echo

x = r[ok] * np.cos(run.scans.angles[ok])
y = r[ok] * np.sin(run.scans.angles[ok])
```

These points are relative to the LiDAR. The LiDAR sits 2.1 cm behind the wheel axle and is
not rotated, so to get them relative to the robot centre just shift x:

```python
x_robot = x + robot.LIDAR_X
y_robot = y + robot.LIDAR_Y
```

### Go through a run in time order

On the robot, a node gets the messages one by one, mixed: a few IMU messages, then wheel
ticks, then a scan, and so on. `events` gives the recorded messages in that same order, so a
filter can be fed exactly like it will be on the robot:

```python
from dfa.replay import events

run = load_run('run3_loop_a')

for t, stream, i in events(run, 'ticks', 'imu', 'scans'):
    if stream == 'ticks':
        left, right = run.ticks.left[i], run.ticks.right[i]     # predict with the wheels
    elif stream == 'imu':
        gyro_z = run.imu.gyro[i, 2]
    elif stream == 'scans':
        ranges = run.scans.ranges[i]                             # correct with the lidar
```

`t` is the time of that message, `stream` says which sensor it is from and `i` is its row in
that sensor's arrays. Leave out the stream names to get all sensors.

### Plot it (optional)

`matplotlib` is not in `requirements.txt`. Install it with `pip install matplotlib` if you
want plots.

```python
import matplotlib.pyplot as plt

run = load_run('run3_loop_a')

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 5))

ax1.plot(run.odom.x, run.odom.y)
ax1.set_title('Create 3 odometry')
ax1.set_xlabel('x [m]')
ax1.set_ylabel('y [m]')
ax1.axis('equal')

r = run.scans.ranges[0]
ok = np.isfinite(r)
ax2.plot(r[ok] * np.cos(run.scans.angles[ok]), r[ok] * np.sin(run.scans.angles[ok]), '.', ms=2)
ax2.plot(0, 0, 'r^')                 # the LiDAR
ax2.set_title('first scan, LiDAR frame')
ax2.axis('equal')

plt.show()
```

## 5. Topics that are not in `run`

`load_run` only reads the topics we need for the filters. A bag has a few more
(`wheel_status`, `tf`, `tf_static`). To read those, use the `mcap` library directly. This is
the same thing `dfa/bags.py` does inside.

See which topics a bag has:

```python
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

from dfa.bags import BAGS_DIR                # data/bags, found from any folder

path = BAGS_DIR / 'run3_loop_a' / 'run3_loop_a_0.mcap'

with open(path, 'rb') as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    for channel in reader.get_summary().channels.values():
        print(channel.topic)
```

Print one message to see its fields:

```python
with open(path, 'rb') as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    for _, channel, message, msg in reader.iter_decoded_messages(topics=['/robot_4/wheel_status']):
        print(msg)
        break
```

Collect a topic into a numpy array:

```python
rows = []
with open(path, 'rb') as f:
    reader = make_reader(f, decoder_factories=[DecoderFactory()])
    for _, channel, message, msg in reader.iter_decoded_messages(topics=['/robot_4/wheel_status']):
        t = message.log_time * 1e-9          # when the bag got it, unix time in s
        rows.append((t, msg.current_ma_left, msg.current_ma_right))

wheel_current = np.array(rows)               # columns: t, left mA, right mA
```

`msg` has the same fields as the ROS message, for example
`msg.pose.pose.position.x` for odometry. Most messages also have `msg.header.stamp`, the time
the sensor measured it. `message.log_time` is when the bag received it, a few ms later.

## 6. Common problems

| Problem | Fix |
|---|---|
| `No module named 'dfa'`, `'mcap'` or `'numpy'` | The venv is not active (`source .venv/bin/activate`), or `pip install -r requirements.txt` was not run in it. |
| `FileNotFoundError` from `load_run` | Check the run name, `list_runs()` shows the right ones. |
| Lots of `nan` after maths on `ranges` | `ranges` has `inf` for missing echoes, filter with `np.isfinite` first. |
| Yaw jumps by about 6.28 | Angles wrap at +-pi. Use `np.unwrap` before plotting or interpolating. |

Other ways to look at the bags: open the `.mcap` file in Foxglove Studio to see the data
without code, or use `ros2 bag info data/bags/run3_loop_a` on a machine with ROS 2.
