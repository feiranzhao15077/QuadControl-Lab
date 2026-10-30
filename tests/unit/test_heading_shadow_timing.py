"""Profiling must not retain a measured sensor or observer through its own method."""

import weakref

import pytest

from tools.heading_shadow_timing import TimedWeakCall


@pytest.mark.parametrize("stage", ["observer", "reference_sample"])
def test_weak_instrumentation_preserves_call_and_releases_method_owner(stage):
    class Owner:
        def calculate(self, value):
            return value * 2

    calls = []

    def measured(name, function, *args):
        calls.append(name)
        return function(*args)

    owner = Owner()
    reference = weakref.ref(owner)
    owner.calculate = TimedWeakCall(measured, stage, owner.calculate)
    wrapper = owner.calculate
    assert wrapper(3) == 6 and calls == [stage]
    del owner
    assert reference() is None
    with pytest.raises(RuntimeError, match="released"):
        wrapper(3)
