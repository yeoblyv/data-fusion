import pytest

from dfa.bags import load_run
from dfa.replay import STREAMS, events


def test_events_are_in_time_order_and_point_at_the_right_message():
    run = load_run('run1_straight')
    evs = list(events(run, 'ticks', 'imu', 'scans'))

    assert len(evs) == run.ticks.t.size + run.imu.t.size + run.scans.t.size
    times = [t for t, _, _ in evs]
    assert times == sorted(times)
    for t, stream, i in evs[::97]:
        assert getattr(run, stream).t[i] == t


def test_events_without_streams_gives_all_of_them():
    run = load_run('run0_static')
    found = {stream for _, stream, _ in events(run)}
    assert found == set(STREAMS) - {'cmd_vel'}  # teleop was not running in run0


def test_unknown_stream_is_an_error():
    with pytest.raises(ValueError):
        list(events(load_run('run0_static'), 'lidar'))
