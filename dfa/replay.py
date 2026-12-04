from collections.abc import Iterator

import numpy as np

from dfa.bags import Run

STREAMS = ('ticks', 'imu', 'odom', 'mouse', 'scans', 'cmd_vel', 'slip')


def events(run: Run, *streams: str) -> Iterator[tuple[float, str, int]]:
    """Yield (t, stream, index) for the given streams, or all of them, sorted by time."""
    streams = streams or STREAMS
    times = [getattr(run, s).t for s in streams]
    t = np.concatenate(times)
    which = np.concatenate([np.full(len(ts), k) for k, ts in enumerate(times)])
    index = np.concatenate([np.arange(len(ts)) for ts in times])
    # stable: equal stamps keep the order of streams
    for j in np.argsort(t, kind='stable'):
        yield float(t[j]), streams[which[j]], int(index[j])
