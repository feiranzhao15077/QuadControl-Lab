"""Directed-cross reuse must preserve every radius and immutable lookup table."""

import numpy as np
import pytest

from navigation.beam_volume import clipped_minimum_radius
from navigation.reused_beam import clipped_minimum_radius as reused


@pytest.mark.parametrize("count", [0, 1, 37, 300])
@pytest.mark.parametrize("scale", [1.0, 1e-10, 1000.0])
def test_reuse_exactly_reproduces_individual_pairs(count, scale):
    rng = np.random.default_rng(567)
    rotation, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    origin = rng.normal(size=3) * scale
    low = rng.normal(size=(count, 3)) * scale
    high = low + rng.uniform(0.01, 3, size=(count, 3)) * scale
    if count:
        low[0], high[0] = origin - 1.0, origin + 1.0
    ul, vl = rng.uniform(-2, 2, size=(2, count))
    uh, vh = ul + 0.2, vl + 0.1
    actual = np.array(
        [
            reused(
                rotation,
                origin,
                low[i],
                high[i],
                ul[i : i + 1],
                uh[i : i + 1],
                vl[i : i + 1],
                vh[i : i + 1],
            )[0]
            for i in range(count)
        ]
    )
    expected = np.array(
        [
            clipped_minimum_radius(
                rotation,
                origin,
                low[i],
                high[i],
                ul[i : i + 1],
                uh[i : i + 1],
                vl[i : i + 1],
                vh[i : i + 1],
            )[0]
            for i in range(count)
        ]
    )
    assert actual.tobytes() == expected.tobytes()


@pytest.mark.parametrize("axis_aligned", [False, True])
@pytest.mark.parametrize("guard", [0.0, 1e-6])
def test_complete_beam_batch_and_near_camera_boundaries(axis_aligned, guard):
    rng = np.random.default_rng(123)
    rotation = np.eye(3) if axis_aligned else np.linalg.qr(rng.normal(size=(3, 3)))[0]
    ul, vl = rng.uniform(-2.0, 2.0, size=(2, 192))
    ul[:3], vl[:3] = [-0.0, 0.0, 1e-12], [0.0, -0.0, -1e-12]
    for distance in (0.0, 1e-12, 1e-9, 1.0, 1000.0):
        low = np.array([distance, -0.4, -0.2])
        high = np.add(low, [0.2, 0.8, 0.4])
        args = rotation, np.zeros(3), low, high, ul, ul + 0.1, vl, vl + 0.1, guard
        assert reused(*args).tobytes() == clipped_minimum_radius(*args).tobytes()


def test_lookup_tables_are_frozen_and_keep_both_directions():
    from navigation.reused_beam import DIRECTED, PAIR_CROSS, TRIPLE_CROSS

    for array in (DIRECTED, PAIR_CROSS, TRIPLE_CROSS):
        with pytest.raises(ValueError):
            array.setflags(write=True)
    pairs = set(map(tuple, DIRECTED))
    assert (0, 2) in pairs and (2, 0) in pairs
