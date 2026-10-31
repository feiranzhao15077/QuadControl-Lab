"""Exact legacy oracle, swept-path risks, geometry replacement and braking fallback."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from navigation import screened_clearance as fast
from navigation.world import Box, ContinuousAudit, segment_box_distance


def dense(start, end, boxes):
    return min((segment_box_distance(start, end, box) for box in boxes), default=math.inf)


def test_seeded_segments_and_points_have_bit_identical_minimum():
    rng = np.random.default_rng(20261031051)
    lows = rng.uniform(-9, 9, (32, 3))
    highs = lows + rng.uniform(.01, 3, (32, 3))
    boxes = tuple(Box(str(i), tuple(low), tuple(high))
                  for i, (low, high) in enumerate(zip(lows, highs, strict=True)))
    index = fast.SegmentBoxIndex(boxes)
    for i in range(1024):
        start = rng.uniform(-10, 10, 3)
        end = start if i % 4 == 0 else rng.uniform(-10, 10, 3)
        assert index.minimum(start, end) == dense(start, end, boxes)


@pytest.mark.parametrize("start,end", [
    ((-1, .5, .5), (2, .5, .5)),  # Endpoints outside, swept segment crosses.
    ((-1, 1, .5), (2, 1, .5)),    # Exact tangency.
    ((-1, 1.0000000000000002, .5), (2, 1.0000000000000002, .5)),
    ((-1, -1, .5), (-.1, -.1, .5)),
    ((0, 0, 0), (0, 0, 0)),
])
def test_crossing_tangency_corners_and_zero_length(start, end):
    boxes = (Box("near", (0, 0, 0), (1, 1, 1)),
             Box("far", (5, 5, 5), (6, 6, 6)))
    assert fast.SegmentBoxIndex(boxes).minimum(start, end) == dense(start, end, boxes)


def test_large_coordinates_fall_back_to_original_solver_and_empty_is_infinite():
    boxes = (Box("large", (1e9, 1e9, 1e9), (1e9 + 1, 1e9 + 1, 1e9 + 1)),)
    start, end = np.zeros(3), np.ones(3)
    assert fast.SegmentBoxIndex(boxes).minimum(start, end) == dense(start, end, boxes)
    assert fast.SegmentBoxIndex(()).minimum(start, end) == math.inf


def test_one_shot_box_iterator_is_snapshotted_before_building_both_bounds():
    boxes = (Box("near", (1, -1, -1), (2, 1, 1)),
             Box("far", (10, 0, 0), (11, 1, 1)))
    direct, iterator = fast.SegmentBoxIndex(boxes), fast.SegmentBoxIndex(iter(boxes))
    np.testing.assert_array_equal(direct.low, iterator.low)
    np.testing.assert_array_equal(direct.high, iterator.high)
    assert direct.minimum((0, 0, 0), (.1, 0, 0)) == iterator.minimum((0, 0, 0), (.1, 0, 0))


def test_far_boxes_are_certifiably_screened_not_all_exactly_recomputed(monkeypatch):
    boxes = (Box("near", (1, -1, -1), (2, 1, 1)),
             *(Box(str(i), (10 + i, 0, 0), (11 + i, 1, 1)) for i in range(64)))
    calls = []

    def solve(start, end, box):
        calls.append(box.id)
        return segment_box_distance(start, end, box)

    monkeypatch.setattr(fast, "segment_box_distance", solve)
    assert fast.SegmentBoxIndex(boxes).minimum((0, 0, 0), (.1, 0, 0)) == .9
    assert calls == ["near"]


def world():
    return SimpleNamespace(
        boxes=(Box("wall", (2, -1, 0), (3, 1, 4)),),
        low=(-10, -10, 0), high=(10, 10, 6), radius=.35, clearance=.25,
    )


def prepare(audit, start, end, bend=0):
    audit.start = np.array(start, dtype=float)
    chord = np.array(end) - start
    audit.stages = [chord + np.array([bend, 0, 0]), chord, chord,
                    chord - np.array([bend, 0, 0])]


def test_continuous_curve_certificates_and_refusals_match_legacy_exactly():
    geometry = world()
    for start, end, bend in [((-4, -3, 2), (-3.9, -2.8, 2.1), .2),
                             ((1, 0, 2), (1, 0, 2), 3.0),
                             ((1, 0, 2), (4, 0, 2), 0)]:
        old, new = ContinuousAudit(geometry), fast.ScreenedContinuousAudit(geometry)
        values = []
        for audit in (old, new):
            prepare(audit, start, end, bend)
            try:
                values.append(audit.committed(0, np.array([*end, 0, 0, 0]), 1.0))
            except RuntimeError as error:
                values.append(str(error))
        assert values[0] == values[1] and old.report() == new.report()


def test_braking_uses_the_entire_legacy_implementation(monkeypatch):
    geometry = world()
    braking = {"brake_start_s": 0, "stop_speed_mps": .02, "stop_dwell_s": .5,
               "maximum_distance_m": .5, "stop_deadline_from_brake_s": 5}
    old = ContinuousAudit(geometry, braking)
    new = fast.ScreenedContinuousAudit(geometry, braking)

    def forbidden(*_):
        raise AssertionError("Braking must retain the dense legacy path")

    monkeypatch.setattr(new.index, "minimum", forbidden)
    for audit in (old, new):
        prepare(audit, (-4, -3, 2), (-4, -3, 2))
    vector = np.array([-4, -3, 2, 0, 0, 0])
    assert old.committed(0, vector, .001) == new.committed(0, vector, .001)
    assert old.report() == new.report()


def test_replaced_geometry_is_not_hidden_by_an_old_index():
    geometry = world()
    audit = fast.ScreenedContinuousAudit(geometry)
    geometry.boxes = (Box("new", (-4.1, -3.1, 1.9), (-3.9, -2.9, 2.1)),)
    prepare(audit, (-4, -3, 2), (-4, -3, 2))
    with pytest.raises(RuntimeError, match="clearance violation"):
        audit.committed(0, np.array([-4, -3, 2, 0, 0, 0]), .001)
