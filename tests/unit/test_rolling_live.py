"""Optional live mode isolation and preset-only command authority."""

import argparse
from types import SimpleNamespace

import pytest

from navigation.operator_task import MissionTask
from navigation.rolling_coverage import ExtensionProofMap
from visualization.__main__ import ViewerSession
from visualization.live_autonomy import LiveAutonomyFlight


def test_optional_display_and_configuration_identity_are_explicit():
    original = LiveAutonomyFlight("forest_l2_medium")
    rolling = LiveAutonomyFlight("forest_l2_medium", rolling_straight=True)
    assert original.configuration_sha256 != rolling.configuration_sha256
    assert not original.screened_clearance and rolling.screened_clearance
    p = rolling.rolling_display(.001)
    assert p["commits"] == p["attempts"] == 0 and p["preset_only"]
    assert p["authority"] == "REFERENCE_PLANNING_ONLY"


def test_rolling_refuses_unvalidated_operator_task_combination():
    with pytest.raises(ValueError, match="preset"):
        LiveAutonomyFlight("forest_l2_medium", rolling_straight=True,
                           mission_task=MissionTask(((5., 0., 2.5),)))


@pytest.mark.parametrize("source,mission", [(None, None), (None, "forest_l2_medium")])
def test_rolling_mode_requires_an_explicit_live_mission(tmp_path, source, mission):
    args = argparse.Namespace(source=source, live_mission=mission, rolling_straight=True,
                              autoplay=False, output_root=tmp_path, duration=10,
                              attitude_step=False, once=True)
    if mission:
        session = ViewerSession(args, SimpleNamespace())
        assert session.screened_clearance and not session.can_edit_task()
    else:
        with pytest.raises(ValueError):
            ViewerSession(args, SimpleNamespace())


def test_preset_only_gate_holds_even_at_fresh_ready_commit():
    viewer = object.__new__(ViewerSession)
    viewer.live_case = "forest_l2_medium"
    viewer.rolling_straight = True
    viewer.live_flight = object()
    viewer.current = SimpleNamespace(state_index=1, mission_state="READY")
    viewer.paused, viewer.completed, viewer._mission_started = True, False, False
    assert not viewer.can_edit_task()


def test_denial_adapter_restores_legacy_proofs_and_has_no_truth_owner():
    calls = []
    observed = SimpleNamespace(certify=lambda *x: calls.append(x) or (True, 9), revision=3)
    adapter = ExtensionProofMap(observed)
    adapter.deny = True
    assert adapter.certify(1, 2, 3) == (False, 0) and not calls
    adapter.deny = False
    assert adapter.certify(1, 2, 3) == (True, 9)
    assert adapter.revision == 3 and not hasattr(adapter, "world")
