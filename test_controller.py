"""Quick checks of controller2d.py. No simulator needed.

Run with:  python3 -m pytest
"""
import math

import numpy as np
import pytest

import controller2d
from controller2d import Controller2D

PATH = [[0.1 * i, 0.0, 5.0] for i in range(400)]       # straight along +x, 5 m/s
RAD_TO_STEER = 180 / 70 / math.pi                      # steer = 1.0 means 70 degrees


def drive(x=10.0, y=0.0, yaw=0.0, v=5.0, frames=1, fps=30.0, path=PATH):
    """Hold the car in one place for some frames and return the controller."""
    c = Controller2D(path)
    for i in range(1, frames + 1):
        c.update_values(x, y, yaw, v, i / fps, i)
        c.update_controls()
    return c


def commands(**kwargs):
    return drive(**kwargs).get_commands()              # throttle, steer, brake


def test_on_the_path_means_no_steering():
    assert abs(commands()[1]) < 1e-6


def test_steers_toward_the_path():
    assert commands(y=-1.0)[1] > 0 and commands(y=1.0)[1] < 0


def test_heading_error_takes_the_short_way_round():
    back = [[-0.1 * i, 0.0, 5.0] for i in range(400)]  # the path points along 180 degrees
    steer = commands(x=-10.0, yaw=math.radians(-175), frames=30, path=back)[1]
    assert -0.2 < steer < 0                            # 5 degrees left, not 355 right


@pytest.mark.parametrize("fps", [10, 30, 60])
def test_steering_rate_does_not_depend_on_the_frame_rate(fps):
    steer = commands(y=-3.0, v=0.0, frames=fps // 10, fps=fps)[1]       # after 0.1 s
    assert steer == pytest.approx(0.1 * controller2d.MAX_STEER_RATE * RAD_TO_STEER)


def test_never_throttle_and_brake_together():
    for v in np.linspace(0, 30, 61):
        throttle, _, brake = commands(v=v)
        assert throttle * brake == 0 and 0 <= throttle <= 1 and 0 <= brake <= 1


def test_full_brake_when_told_to_stop_and_almost_stopped():
    stop = [[0.1 * i, 0.0, 0.0] for i in range(400)]
    assert commands(v=0.2, path=stop)[2] == 1.0


def test_integral_can_reach_full_throttle_and_no_more():
    c = drive(v=4.0, frames=3000)                      # 1 m/s too slow for 100 s
    assert controller2d.KI * c.vars.speed_error_integral == pytest.approx(1.0)


def test_no_derivative_kick_on_the_first_frame():
    assert commands(v=4.0)[0] == pytest.approx(controller2d.KP, abs=0.01)


@pytest.mark.parametrize("bad", range(5))              # x, y, yaw, speed, time
def test_one_bad_reading_is_ignored(bad):
    c = drive(y=-0.2, v=4.5, frames=30)
    before = c.get_commands()
    reading = [10.0, -0.2, 0.0, 4.5, 31 / 30]
    reading[bad] = float("nan")
    c.update_values(*reading, 31)
    c.update_controls()
    assert c.get_commands() == before                  # holds the last commands
    c.update_values(10.0, -0.2, 0.0, 4.5, 32 / 30, 32)
    c.update_controls()
    assert c.get_commands() == pytest.approx(before, abs=0.01)


def test_a_repeated_time_stamp_changes_nothing():
    c = drive(y=-0.2, v=4.5, frames=30)
    before, integral = c.get_commands(), c.vars.speed_error_integral
    c.update_values(10.0, -0.2, 0.0, 4.0, 1.0, 31)     # new speed, same time
    c.update_controls()
    assert c.get_commands() == before and c.vars.speed_error_integral == integral


def test_target_speed_comes_from_the_closest_waypoint():
    ramp = [[float(i), 0.0, 5.0 + i] for i in range(20)]
    c = Controller2D(ramp)
    for x, expected in ((-3.0, 5.0), (7.2, 12.0), (30.0, 24.0)):
        c.update_values(x, 0.5, 0.0, 5.0, 0.1, 1)
        c.update_desired_speed()
        assert c._desired_speed == expected
