"""Approach planning preserves final-task identity on success and rejection."""

from types import SimpleNamespace

import numpy as np
import pytest

from navigation.curve_runway_approach import ApproachRunwayNavigator
from navigation.online import NavigationRejected, ObservedNavigator


@pytest.mark.parametrize("rejected", [False, True])
def test_approach_preserves_final_goal_and_arrivals(monkeypatch, rejected):
    nav = object.__new__(ApproachRunwayNavigator)
    goal = np.array([3., 0., 2.5])
    cruise = {"speed_mps": 1.}
    arrivals = [(float("inf"), goal.copy())]
    nav.plan = SimpleNamespace(goal=goal, limits=cruise, arrivals=arrivals.copy())
    nav.active_splices = 0
    nav.runway_started = False
    nav.turn = {"launch_enu_m": [-1., -2., 2.5]}
    nav.runway = {"entry_reference_limits": {"speed_mps": .3}}
    nav.plans = 2
    nav.executed_reference_length = 2.
    live_map = nav.map = object()

    def propose(self, step, start, state):
        assert self.map is live_map
        assert np.array_equal(self.plan.goal, [-1., -2., 2.5])
        assert self.plan.limits["speed_mps"] == .3
        self.plan.arrivals[0] = (25., self.plan.goal.copy())
        self.plans += 1
        self.executed_reference_length += 1.
        if rejected:
            raise NavigationRejected("TEST_REJECTION")

    monkeypatch.setattr(ObservedNavigator, "_replan", propose)
    if rejected:
        with pytest.raises(NavigationRejected, match="TEST_REJECTION"):
            nav._replan(None, np.array([-2., -2., 2.5]), None)
    else:
        nav._replan(None, np.array([-2., -2., 2.5]), None)
    assert nav.plan.goal is goal and nav.plan.limits is cruise
    assert nav.plan.arrivals[0] is arrivals[0]
    assert nav.plans == 3 and nav.executed_reference_length == 3.
    assert nav.map is live_map


def test_unadmitted_turn_keeps_terminal_stop():
    nav = object.__new__(ApproachRunwayNavigator)
    nav.active_splices = 0
    nav.runway_started = True
    with pytest.raises(NavigationRejected, match="RUNWAY_TURN_NOT_ADMITTED"):
        nav._replan(None, np.array([3., -2., 2.5]), None)
