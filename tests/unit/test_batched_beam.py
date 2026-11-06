"""Grouping must preserve every radius, including degenerate and chunk edges."""

import numpy as np
import pytest

from navigation.batched_beam import batched_minimum_radius
from navigation.batched_depth import BatchedFiniteFovDepth, BatchedScreenedDepth
from navigation.beam_volume import clipped_minimum_radius
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.screened_depth import ScreenedDepth


@pytest.mark.parametrize("count", [0, 1, 37, 300])
@pytest.mark.parametrize("scale", [1.0, 1e-10, 1000.0])
def test_batch_exactly_reproduces_individual_pairs(count, scale):
    rng = np.random.default_rng(567)
    rotation, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    origin = rng.normal(size=3) * scale
    low = rng.normal(size=(count, 3)) * scale
    high = low + rng.uniform(0.01, 3, size=(count, 3)) * scale
    if count:
        low[0], high[0] = origin - 1.0, origin + 1.0
    ul, vl = rng.uniform(-2, 2, size=(2, count))
    uh, vh = ul + 0.2, vl + 0.1
    actual = batched_minimum_radius(rotation, origin, low, high, ul, uh, vl, vh)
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


def test_screening_and_support_prior_wrap_batch_implementation():
    mro = BatchedScreenedDepth.mro()
    assert mro.index(ScreenedDepth) < mro.index(SupportPlaneFilteredDepth)
    assert mro.index(SupportPlaneFilteredDepth) < mro.index(BatchedFiniteFovDepth)
