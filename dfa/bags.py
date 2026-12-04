from dataclasses import dataclass
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

BAGS_DIR = Path(__file__).resolve().parent.parent / 'data' / 'bags'

# without the /robot_N prefix
TOPICS = ('wheel_ticks', 'imu', 'odom', 'mouse', 'scan', 'cmd_vel', 'slip_status')


# SI units everywhere (m, rad, s)
@dataclass
class WheelTicks:
    t: np.ndarray
    left: np.ndarray  # counts since robot boot, not 0 at the start of a run
    right: np.ndarray


@dataclass
class Imu:
    t: np.ndarray
    gyro: np.ndarray  # (N, 3)
    accel: np.ndarray  # (N, 3)
    yaw: np.ndarray


@dataclass
class Odom:
    t: np.ndarray
    x: np.ndarray  # robot's odom frame, not the arena
    y: np.ndarray
    yaw: np.ndarray
    v: np.ndarray
    w: np.ndarray


@dataclass
class Mouse:
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    squal: np.ndarray


@dataclass
class Scans:
    t: np.ndarray
    ranges: np.ndarray  # (N, rays), inf = no return
    angles: np.ndarray
    range_min: float
    range_max: float


@dataclass
class CmdVel:
    t: np.ndarray  # bag receive time, Twist has no stamp
    v: np.ndarray
    w: np.ndarray


@dataclass
class Slip:
    t: np.ndarray
    slipping: np.ndarray


@dataclass
class Run:
    name: str
    start_time: float  # unix time of the first message, every t counts from here
    ticks: WheelTicks
    imu: Imu
    odom: Odom
    mouse: Mouse
    scans: Scans
    cmd_vel: CmdVel
    slip: Slip


def list_runs(bags_dir: Path = BAGS_DIR) -> list[str]:
    return sorted(p.name for p in Path(bags_dir).iterdir() if p.is_dir())


def yaw_from_quat(x, y, z, w):
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _table(rows: list, n_cols: int) -> np.ndarray:
    # reshape so a topic without messages (cmd_vel in run0) still has n_cols columns
    return np.array(rows, dtype=float).reshape(-1, n_cols)


def load_run(name: str, bags_dir: Path = BAGS_DIR) -> Run:
    path = Path(bags_dir) / name / f'{name}_0.mcap'
    rows = {key: [] for key in TOPICS}
    ranges = []
    scan_info = None

    with open(path, 'rb') as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        summary = reader.get_summary()
        start_ns = summary.statistics.message_start_time
        topics = [c.topic for c in summary.channels.values() if c.topic.split('/')[-1] in TOPICS]

        for _, channel, message, msg in reader.iter_decoded_messages(topics=topics):
            key = channel.topic.split('/')[-1]
            # measurement time, the log time is a few ms later
            if hasattr(msg, 'header'):
                stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            else:
                stamp_ns = message.log_time
            t = (stamp_ns - start_ns) * 1e-9

            if key == 'wheel_ticks':
                rows[key].append((t, msg.ticks_left, msg.ticks_right))
            elif key == 'imu':
                g, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
                rows[key].append((t, g.x, g.y, g.z, a.x, a.y, a.z, q.x, q.y, q.z, q.w))
            elif key == 'odom':
                p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
                rows[key].append((t, p.x, p.y, q.x, q.y, q.z, q.w, tw.linear.x, tw.angular.z))
            elif key == 'mouse':
                rows[key].append((t, msg.integrated_x, msg.integrated_y, msg.last_squal))
            elif key == 'scan':
                rows[key].append((t,))
                ranges.append(msg.ranges)
                scan_info = msg
            elif key == 'cmd_vel':
                rows[key].append((t, msg.linear.x, msg.angular.z))
            elif key == 'slip_status':
                rows[key].append((t, msg.is_slipping))

    ticks = _table(rows['wheel_ticks'], 3)
    imu = _table(rows['imu'], 11)
    odom = _table(rows['odom'], 9)
    mouse = _table(rows['mouse'], 4)
    cmd = _table(rows['cmd_vel'], 3)
    slip = _table(rows['slip_status'], 2)

    n_rays = len(scan_info.ranges)
    angles = scan_info.angle_min + np.arange(n_rays) * scan_info.angle_increment

    return Run(
        name=name,
        start_time=start_ns * 1e-9,
        ticks=WheelTicks(ticks[:, 0], ticks[:, 1].astype(np.int64), ticks[:, 2].astype(np.int64)),
        imu=Imu(imu[:, 0], imu[:, 1:4], imu[:, 4:7], yaw_from_quat(*imu[:, 7:11].T)),
        odom=Odom(
            odom[:, 0],
            odom[:, 1],
            odom[:, 2],
            yaw_from_quat(*odom[:, 3:7].T),
            odom[:, 7],
            odom[:, 8],
        ),
        mouse=Mouse(mouse[:, 0], mouse[:, 1], mouse[:, 2], mouse[:, 3].astype(np.int64)),
        scans=Scans(
            _table(rows['scan'], 1)[:, 0],
            np.array(ranges, dtype=np.float32).reshape(-1, n_rays),
            angles,
            scan_info.range_min,
            scan_info.range_max,
        ),
        cmd_vel=CmdVel(cmd[:, 0], cmd[:, 1], cmd[:, 2]),
        slip=Slip(slip[:, 0], slip[:, 1].astype(bool)),
    )
