"""Convert the /odom and /scan topics of every bag in data/bags/ to CSV.

Output per run: data/csv/<run>/odom.csv and data/csv/<run>/scan.csv

odom.csv (nav_msgs/Odometry, one row per message):
    t            header stamp [s] (robot clock)
    t_log        time the message was logged in the bag [s]
    x, y, z      position in frame `odom` [m]
    qx..qw       orientation quaternion
    yaw          heading derived from the quaternion [rad]
    vx, vy, vz   linear velocity in `base_footprint` [m/s]
    wx, wy, wz   angular velocity in `base_footprint` [rad/s]
    (covariances are not exported: the Create 3 publishes them as all zeros)

scan.csv (sensor_msgs/LaserScan, one row per scan):
    t, t_log, angle_min, angle_increment, range_min, range_max,
    r0 .. r{N-1}  ranges [m]; inf/NaN = no return (written as empty)
    Ray i has angle  angle_min + i * angle_increment  in `laser_frame`.

Usage:  python mcap_convert_csv.py [--bags data/bags] [--out data/csv] [--intensities]
"""

import argparse
import math
from pathlib import Path

import numpy as np
import pandas as pd
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

NS = "/robot_4"


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fix_time_cols(df):
    """Write absolute times with ns precision (float_format would round them to seconds)."""
    for c in ("t", "t_log"):
        if c in df:
            df[c] = df[c].map(lambda v: f"{v:.9f}")


def convert_bag(mcap_file: Path, out_dir: Path, intensities: bool):
    odom_rows, scan_rows, scan_int = [], [], []
    with open(mcap_file, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, channel, message, msg in reader.iter_decoded_messages(
            topics=[f"{NS}/odom", f"{NS}/scan"]
        ):
            t_log = message.log_time * 1e-9
            if channel.topic.endswith("/odom"):
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                v, w = msg.twist.twist.linear, msg.twist.twist.angular
                odom_rows.append((
                    stamp(msg.header), t_log, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                    yaw_from_quat(q), v.x, v.y, v.z, w.x, w.y, w.z,
                ))
            else:
                scan_rows.append(
                    [stamp(msg.header), t_log, msg.angle_min, msg.angle_increment,
                     msg.range_min, msg.range_max] + list(msg.ranges)
                )
                if intensities:
                    scan_int.append([stamp(msg.header)] + list(msg.intensities))

    out_dir.mkdir(parents=True, exist_ok=True)

    odom = pd.DataFrame(odom_rows, columns=[
        "t", "t_log", "x", "y", "z", "qx", "qy", "qz", "qw", "yaw",
        "vx", "vy", "vz", "wx", "wy", "wz",
    ])
    fix_time_cols(odom)
    odom.to_csv(out_dir / "odom.csv", index=False, float_format="%.9g")

    n = max(len(r) for r in scan_rows) - 6
    scan = pd.DataFrame(scan_rows, columns=[
        "t", "t_log", "angle_min", "angle_increment", "range_min", "range_max",
    ] + [f"r{i}" for i in range(n)])
    scan = scan.replace([np.inf, -np.inf], np.nan)
    fix_time_cols(scan)
    scan.to_csv(out_dir / "scan.csv", index=False, float_format="%.6g")

    if intensities:
        cols = ["t"] + [f"i{i}" for i in range(len(scan_int[0]) - 1)]
        ints = pd.DataFrame(scan_int, columns=cols)
        fix_time_cols(ints)
        ints.to_csv(
            out_dir / "scan_intensities.csv", index=False, float_format="%.6g")

    print(f"{mcap_file.parent.name}: odom {len(odom)} rows, scan {len(scan)} rows x {n} rays")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bags", type=Path, default=Path("data/bags"))
    ap.add_argument("--out", type=Path, default=Path("data/csv"))
    ap.add_argument("--intensities", action="store_true", help="also write scan intensities")
    args = ap.parse_args()

    for mcap_file in sorted(args.bags.glob("*/*.mcap")):
        convert_bag(mcap_file, args.out / mcap_file.parent.name, args.intensities)


if __name__ == "__main__":
    main()
