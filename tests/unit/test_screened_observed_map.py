"""Validate conservative view screening and occupancy-version cache invalidation."""

import numpy as np
import pytest

from core.contracts.depth_measurement import DepthFrame, view_rotation
from navigation.observed_map import LocatedView, ObservedMap
from navigation.screened_observed_map import ScreenedObservedMap
from navigation.batched_view_map import BatchedViewObservedMap
from navigation.unknown import configuration, navigator_settings
from navigation.world import Box


@pytest.mark.parametrize("volume_v2", [False, True])
@pytest.mark.parametrize("map_cls", [ScreenedObservedMap, BatchedViewObservedMap])
def test_screened_coverage_preserves_padded_corner_and_ball_results(map_cls, volume_v2):
    settings = navigator_settings(configuration())
    if volume_v2:
        settings["navigation"]["certificate_model"] = "EUCLIDEAN_BEAM_UNION_V2"
    original, screened = (cls(settings) for cls in (ObservedMap, map_cls))
    rng = np.random.default_rng(481)
    for round_index in range(2):
        for index in range(6):
            packet = DepthFrame(0., 0, 6*round_index+index, index, np.full(96, 4.),
                                rng.uniform(1., 4., 96), np.zeros(96, dtype=bool))
            view = LocatedView(packet, np.array([0., 0., 2.5])+round_index*.03,
                               view_rotation(index), "ESTIMATED")
            for space in (original, screened):
                space.views[index] = view
                space.scan_views[(index, 0.)] = view
        # Tight batches can exclude several cameras. Include positive, negative,
        # boundary, and radial cases with both point and volume queries.
        for center in ([0., 0., 2.5], [2., 0., 2.5], [-2., .1, 2.5],
                       [1.9, 3.3, 2.5], [4., 0., 2.5], [4.1, 0., 2.5]):
            lo = np.array(center) + rng.uniform(-.1, .1, size=(32, 3))
            hi = lo + rng.uniform(0., .1, size=(32, 3))
            for high in (lo, hi):
                assert np.array_equal(original._covered(lo, high), screened._covered(lo, high))
            assert len(list(screened.evidence_views)) == 6


@pytest.mark.parametrize("map_cls", [ScreenedObservedMap, BatchedViewObservedMap])
def test_screened_capsules_keep_boundary_and_degenerate_coverage(map_cls):
    settings = navigator_settings(configuration())
    settings["navigation"]["certificate_model"] = "EUCLIDEAN_BEAM_UNION_V2"
    original, screened = (cls(settings) for cls in (ObservedMap, map_cls))
    start, end = np.array([0., 0., 2.5]), np.array([2., 0., 2.5])
    for space in (original, screened):
        space.certified_capsules = [(start, start), (start, end)]
    points = np.array([[1., y, 2.5] for y in (0., original.radius - 1e-8,
                                              original.radius, original.radius + 1e-8)]
                      + [[-original.radius / 2, 0., 2.5], [2. + 2*original.radius, 0., 2.5]])
    expected = original._covered(points, points)
    assert expected.tolist() == [True, True, False, False, True, False]
    assert np.array_equal(expected, screened._covered(points, points))


@pytest.mark.parametrize("map_cls", [ScreenedObservedMap, BatchedViewObservedMap])
def test_line_cache_is_invalidated_by_new_observed_columns(map_cls):
    space = map_cls(navigator_settings(configuration()))
    start, end = (-1., 0., 2.5), (1., 0., 2.5)
    assert space.line_free(start, end) and space.line_free(start, end)
    space.boxes = (Box("new", (-.1, -.1, 0.), (.1, .1, 4.)),)
    assert not space.line_free(start, end) and not space.line_free(start, end)
    space.boxes = ()
    assert space.line_free(start, end)


@pytest.mark.parametrize("map_cls", [ScreenedObservedMap, BatchedViewObservedMap])
def test_sphere_farthest_corner_and_parallel_slab_keep_inclusive_boundaries(map_cls):
    settings = navigator_settings(configuration())
    original, screened = (cls(settings) for cls in (ObservedMap, map_cls))
    center = np.array([0.5, 0., 2.5])
    low = np.array([[.0, -.3, 2.4], [.2, -.1, 2.49], [.48, -.05, 2.4]])
    high = np.array([[.3, .1, 2.8], [.7, .12, 2.51], [.57, .06, 2.6]])
    for space in (original, screened):
        space.spheres = [(center, .31)]
        space.boxes = (Box("column", (-.1, -.1, 0.), (.1, .1, 4.)),)
    assert np.array_equal(original._covered(low, high), screened._covered(low, high))
    boundary = .1 + screened.inflation
    for y in (np.nextafter(boundary, -np.inf), boundary, np.nextafter(boundary, np.inf)):
        start, end = (-1., y, 2.5), (1., y, 2.5)
        assert original.line_free(start, end) == screened.line_free(start, end)
