"""Accept serialization roundoff while rejecting real clock differences."""

import pytest

from tools.accept_live_mission_viewer import timestamp_error


def test_unity_decimal_shortening_preserves_the_same_committed_millisecond():
    assert .141 != 141 * .001
    assert timestamp_error(.141, 141 * .001, 1e-12) < 1e-15


@pytest.mark.parametrize("actual", [.14101, float("nan")])
def test_real_clock_shift_or_nonfinite_time_is_rejected(actual):
    with pytest.raises(AssertionError, match="timestamp"):
        timestamp_error(actual, .141, 1e-12)
