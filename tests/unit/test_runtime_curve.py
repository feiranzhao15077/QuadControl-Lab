"""Prepared control points must preserve the existing reference numerics."""

import numpy as np

from navigation.curve_certificate import CurveSegment
from navigation.runtime_curve import PreparedCurve


def test_prepared_curve_evaluation_preserves_pva_and_jerk_bytes():
    controls = np.array([[0., 0., 2.5], [.1, 0., 2.5], [.2, .1, 2.5],
                         [.5, .5, 2.5], [.5, .5, 2.5], [.5, .5, 2.5]])
    original = CurveSegment(12., 4.25, controls)
    prepared = PreparedCurve(12., 4.25, controls)
    for t in np.linspace(11.9, 16.35, 301):
        a, b = original.evaluate(t), prepared.evaluate(t)
        for name in ("position_ref_world_m", "velocity_ref_world_mps", "acceleration_ref_world_mps2"):
            assert getattr(a, name).tobytes() == getattr(b, name).tobytes()
        assert original.jerk(t) == prepared.jerk(t)
