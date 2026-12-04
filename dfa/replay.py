"""Go through a recorded run message by message, in time order, like a node on the robot.

    from dfa.bags import load_run
    from dfa.replay import events

    run = load_run('run3_loop_a')
    for t, stream, i in events(run, 'ticks', 'imu', 'scans'):
        if stream == 'ticks':
            ekf.on_ticks(t, run.ticks.left[i], run.ticks.right[i])
        ...

On the robot the same ekf.on_... calls happen in the ROS callbacks, so code tested here
gets the messages in the same order there.
"""

from collections.abc import Iterator

import numpy as np

from dfa.bags import Run

STREAMS = ('ticks', 'imu', 'odom', 'mouse', 'scans', 'cmd_vel', 'slip')


def events(run: Run, *streams: str) -> Iterator[tuple[float, str, int]]:
    """Yield (t, stream, index) for the given streams (all if none), sorted by time."""
    streams = streams or STREAMS
    unknown = set(streams) - set(STREAMS)
    if unknown:
        raise ValueError(f'unknown streams {sorted(unknown)}, use some of {STREAMS}')

    times = [getattr(run, s).t for s in streams]
    t = np.concatenate(times)
    which = np.concatenate([np.full(len(ts), k) for k, ts in enumerate(times)])
    index = np.concatenate([np.arange(len(ts)) for ts in times])
    # stable, so messages with the same stamp keep the order of `streams`
    for j in np.argsort(t, kind='stable'):
        yield float(t[j]), streams[which[j]], int(index[j])
