import numpy as np
import pytest

from navigation.continuous_curve import executed_prefix_length, polygon_length
from navigation.curve_certificate import CurveSegment
from tools.audit_curve_certificate import restrict_matrix


def test_prefix_budget_keeps_an_upper_bound_on_the_executed_curve():
    controls = np.array([[0., 0., 2.5], [.1, 0., 2.5], [.2, .1, 2.5],
                         [.5, .5, 2.5], [.5, .5, 2.5], [.5, .5, 2.5]])
    curve = CurveSegment(10., 8., controls)
    assert executed_prefix_length(curve, 10.) == 0
    assert executed_prefix_length(curve, 18.) == polygon_length(controls)
    for fraction in (.23, .55, .91):
        end = curve.start_s + fraction * curve.duration_s
        budget = executed_prefix_length(curve, end)
        independent = polygon_length(restrict_matrix(5, 0., fraction) @ controls)
        trace = [curve.derivative(t, 0) for t in np.linspace(curve.start_s, end, 257)]
        assert polygon_length(trace) <= budget <= polygon_length(controls)
        assert budget == pytest.approx(independent, abs=1e-12)
    with pytest.raises(ValueError):
        executed_prefix_length(curve, 18.1)
