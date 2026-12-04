from dfa.bags import load_run
from dfa.replay import STREAMS, events


def test_events_sorted():
    run = load_run('run1_straight')
    evs = list(events(run, 'ticks', 'imu', 'scans'))

    assert len(evs) == run.ticks.t.size + run.imu.t.size + run.scans.t.size
    times = [t for t, _, _ in evs]
    assert times == sorted(times)
    for t, stream, i in evs:
        assert getattr(run, stream).t[i] == t


def test_all_streams_by_default():
    found = {stream for _, stream, _ in events(load_run('run0_static'))}
    assert found == set(STREAMS) - {'cmd_vel'}
