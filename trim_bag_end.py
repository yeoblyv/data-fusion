#!/usr/bin/env python3
"""
Trim the standstill at the end of a ROS 2 bag (MCAP), without ROS 2.

Motion is detected from wheel_ticks: the robot moves when the tick count changes.
Everything after (last movement + KEEP seconds) is dropped. The standstill at the
START is kept (useful for bias/noise). All topics are copied byte-for-byte
(no decoding/re-encoding), so the trimmed bag reads exactly like the original.

Usage:
    python3 trim_bag_end.py <bag_dir_or_mcap> [--keep 3.0] [--end T]

    --keep  seconds of standstill to keep after the last movement (default 3 s)
    --end   manual cut time in seconds since bag start (overrides detection),
            e.g. if the robot was picked up after it stopped

Output: <bag_dir>_trimmed/<name>_trimmed.mcap
Needs: pip install mcap mcap-ros2-support
"""
import argparse
import glob
import os
import sys

from mcap.reader import make_reader
from mcap.writer import Writer
from mcap_ros2.decoder import DecoderFactory

TICK_M = 0.4446e-3   # m per encoder tick (iRobot docs: 508.8 ticks/rev, r = 0.036 m)
GAP_S = 2.0          # pauses shorter than this belong to the same motion segment


def find_mcap(path):
    if os.path.isfile(path):
        return path
    files = sorted(glob.glob(os.path.join(path, "*.mcap")))
    if not files:
        sys.exit(f"No .mcap file found in {path}")
    if len(files) > 1:
        print(f"Warning: {len(files)} .mcap files, using only {files[0]}")
    return files[0]


def read_ticks(mcap_path):
    """Return lists (t [s, log time], left, right) for the wheel_ticks topic."""
    t, left, right = [], [], []
    with open(mcap_path, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        topics = [c.topic for c in reader.get_summary().channels.values()]
        tick_topics = [tp for tp in topics if tp.endswith("wheel_ticks")]
        if not tick_topics:
            sys.exit(f"No wheel_ticks topic. Topics: {topics}")
        for _, _, msg, ros in reader.iter_decoded_messages(topics=tick_topics):
            t.append(msg.log_time * 1e-9)
            left.append(ros.ticks_left)
            right.append(ros.ticks_right)
    return t, left, right


def motion_segments(t, left, right):
    """Group the tick changes into motion segments [(t_start, t_end), ...]."""
    moving_t = [t[i] for i in range(1, len(t))
                if left[i] != left[i - 1] or right[i] != right[i - 1]]
    segs = []
    for tm in moving_t:
        if segs and tm - segs[-1][1] <= GAP_S:
            segs[-1][1] = tm
        else:
            segs.append([tm, tm])
    return segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--keep", type=float, default=3.0)
    ap.add_argument("--end", type=float, default=None)
    args = ap.parse_args()

    src = find_mcap(args.bag)
    t, left, right = read_ticks(src)
    t0, t_last = t[0], t[-1]

    # Distance per wheel (sum of |tick steps|), as a sanity check on the run
    dist_l = sum(abs(left[i] - left[i - 1]) for i in range(1, len(t))) * TICK_M
    dist_r = sum(abs(right[i] - right[i - 1]) for i in range(1, len(t))) * TICK_M

    segs = motion_segments(t, left, right)
    print(f"Bag: {src}")
    print(f"Length (wheel_ticks): {t_last - t0:.1f} s, {len(t)} msgs")
    print(f"Wheel travel |left| = {dist_l:.2f} m, |right| = {dist_r:.2f} m")
    print(f"{len(segs)} motion segments (pauses > {GAP_S} s split them):")
    for i, (a, b) in enumerate(segs):
        print(f"  {i:3d}: {a - t0:8.1f} – {b - t0:8.1f} s  ({b - a:6.1f} s)")
    if not segs:
        sys.exit("The robot never moved; nothing to trim.")

    if args.end is not None:
        t_cut = t0 + args.end
        print(f"\nManual cut at {args.end:.1f} s")
    else:
        t_cut = segs[-1][1] + args.keep
        print(f"\nLast movement at {segs[-1][1] - t0:.1f} s, "
              f"cut at {t_cut - t0:.1f} s (+{args.keep} s standstill kept)")
    print(f"Removing {max(0.0, t_last - t_cut):.1f} s from the end")

    # Copy every message with log_time <= t_cut, raw bytes, all topics
    out_dir = os.path.normpath(args.bag).rstrip(os.sep)
    out_dir = (os.path.dirname(out_dir) if os.path.isfile(args.bag) else out_dir) + "_trimmed"
    os.makedirs(out_dir, exist_ok=True)
    dst = os.path.join(out_dir, os.path.basename(src).replace(".mcap", "_trimmed.mcap"))
    cut_ns = int(t_cut * 1e9)

    n_in = n_out = 0
    with open(src, "rb") as fin, open(dst, "wb") as fout:
        reader = make_reader(fin)
        writer = Writer(fout)
        writer.start(profile=reader.get_header().profile, library="trim_bag_end.py")
        schema_map, chan_map = {}, {}
        for schema, channel, msg in reader.iter_messages(log_time_order=True):
            n_in += 1
            if msg.log_time > cut_ns:
                continue
            if schema is not None and schema.id not in schema_map:
                schema_map[schema.id] = writer.register_schema(
                    schema.name, schema.encoding, schema.data)
            if channel.id not in chan_map:
                chan_map[channel.id] = writer.register_channel(
                    channel.topic, channel.message_encoding,
                    schema_map.get(schema.id, 0) if schema else 0, channel.metadata)
            writer.add_message(chan_map[channel.id], msg.log_time, msg.data,
                               msg.publish_time, msg.sequence)
            n_out += 1
        writer.finish()

    print(f"Wrote {n_out}/{n_in} messages to {dst}")


if __name__ == "__main__":
    main()
