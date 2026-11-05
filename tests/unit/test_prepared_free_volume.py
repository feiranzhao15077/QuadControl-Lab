"""Prepared calibration must preserve the frozen support and ball decisions."""

import numpy as np
import pytest

from core.contracts.depth_measurement import calibration
from navigation.free_volume import balls_in_view, cone_support
from navigation.prepared_free_volume import PreparedBeamVolume


@pytest.mark.parametrize("shape", [(12, 8), (16, 12)])
def test_prepared_beam_algebra_is_exact(shape):
    ul, uh, vl, vh, _ = calibration(dict(width=shape[0], height=shape[1],
                                       horizontal_fov_deg=120., vertical_fov_deg=120.))
    prepared = PreparedBeamVolume(ul, uh, vl, vh)
    rng = np.random.default_rng(821)
    points = rng.normal(size=(256, 3))
    points[:8] = [[0., 0., 0.], [1., 0., 0.], [-1., 0., 0.],
                  [1., ul.min(), vl.min()], [1., uh.max(), vh.max()],
                  [1e-12, 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    radii = rng.uniform(0., .15, len(points))
    bounds = rng.uniform(.1, 6., len(ul))
    for scale in (1e-9, 1., 4., 1000.):
        centers = points * scale
        assert cone_support(centers, ul, uh, vl, vh).tobytes() == prepared.cone_support(centers).tobytes()
        assert np.array_equal(balls_in_view(centers, radii, bounds, ul, uh, vl, vh),
                              prepared.balls_in_view(centers, radii, bounds))
    empty = np.empty((0, 3))
    assert prepared.balls_in_view(empty, np.empty(0), bounds).shape == (0,)


def test_tail_screen_preserves_radial_boundary_and_subset_decisions():
    ul, uh, vl, vh, _ = calibration(dict(width=16, height=12,
                                       horizontal_fov_deg=120., vertical_fov_deg=120.))
    prepared = PreparedBeamVolume(ul, uh, vl, vh)
    points = np.array([[1., 0., 0.], [1., .05, -.05]])
    radii = np.array([.03, .03])
    for radial in (1.03, np.nextafter(1.03, 0.), np.nextafter(1.03, np.inf), 6.):
        bounds = np.full(len(ul), radial)
        assert np.array_equal(balls_in_view(points, radii, bounds, ul, uh, vl, vh),
                              prepared.balls_in_view(points, radii, bounds))
        bounds[::7] = .9
        assert np.array_equal(balls_in_view(points, radii, bounds, ul, uh, vl, vh),
                              prepared.balls_in_view(points, radii, bounds))
