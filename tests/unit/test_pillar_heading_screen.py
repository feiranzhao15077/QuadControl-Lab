"""Bounded candidate behavior at heading wrap, velocity loss and FOV boundaries."""

import math

import numpy as np

from tools.screen_pillar_heading import BoundedHeading, fov_margin

SETTINGS = {'minimum_horizontal_speed_mps': .06, 'angle_gain_per_s': 2.,
            'rate_cap_radps': .15, 'acceleration_cap_radps2': .3}


def test_short_turn_across_pi_and_bounded_slew():
    candidate = BoundedHeading(SETTINGS)
    candidate.angle = math.radians(179)
    velocity = [math.cos(math.radians(-179)), math.sin(math.radians(-179))]
    previous = 0.
    for _ in range(300):
        angle, rate = candidate.step(velocity, .01)
        assert abs(rate) <= .15+1e-12
        assert abs(rate-previous)/.01 <= .3+1e-12
        previous = rate
    assert 179 < math.degrees(angle) < 182


def test_velocity_loss_decays_rate_without_heading_reset():
    candidate = BoundedHeading(SETTINGS)
    for _ in range(100):
        candidate.step([0., .5], .01)
    before = candidate.angle
    for _ in range(100):
        candidate.step([0., 0.], .01)
    assert candidate.angle >= before > 0.
    assert abs(candidate.rate) < 1e-12


def test_forward_and_side_probe_are_distinguished_without_depth_reuse():
    edge = math.tan(math.pi/3)
    bounds = tuple(np.array([v]) for v in (-edge, edge, -edge, edge))
    assert fov_margin([1., 0., 0.], .1, bounds) > 0
    assert fov_margin([0., 1., 0.], .1, bounds) < 0
