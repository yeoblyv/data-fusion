import math

import numpy as np
import pytest

from dfa import robot
from dfa.bags import list_runs, load_run, yaw_from_quat


@pytest.mark.parametrize('deg', [0, 45, 90, 170, -170, -90])
def test_yaw_from_quat(deg):
    yaw = math.radians(deg)
    assert yaw_from_quat(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


@pytest.mark.parametrize('name', list_runs())
def test_streams_are_sorted_and_shaped(name):
    run = load_run(name)
    for stream in (run.ticks, run.imu, run.odom, run.mouse, run.scans, run.slip):
        assert stream.t.size > 0
        assert np.all(np.diff(stream.t) >= 0)
    assert run.scans.ranges.shape == (run.scans.t.size, run.scans.angles.size)
    assert run.imu.gyro.shape == (run.imu.t.size, 3)


def test_static_run_has_no_cmd_vel():
    # teleop was not running in run0, the loader must still give empty arrays
    cmd = load_run('run0_static').cmd_vel
    assert cmd.t.shape == cmd.v.shape == (0,)


def test_ticks_and_gyro_agree_on_turning():
    # if left/right or the gyro sign got mixed up, the two turn rates would not match
    run = load_run('run2_rotate')
    t = run.ticks.t
    d_left = np.diff(run.ticks.left) * robot.DIST_PER_TICK
    d_right = np.diff(run.ticks.right) * robot.DIST_PER_TICK
    w_wheels = (d_right - d_left) / robot.WHEEL_BASE / np.diff(t)
    w_gyro = np.interp(t[1:], run.imu.t, run.imu.gyro[:, 2])
    assert np.corrcoef(w_wheels, w_gyro)[0, 1] > 0.9
