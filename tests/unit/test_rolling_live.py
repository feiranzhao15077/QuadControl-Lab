"""Optional live mode isolation and preset-only command authority."""

import argparse
from types import SimpleNamespace

import pytest

from navigation.operator_task import MissionTask
from navigation.curve_certificate import CurveSegment
from navigation.rolling_coverage import ExtensionProofMap
from visualization.__main__ import ViewerSession
from visualization.live_autonomy import LiveAutonomyFlight


def test_curve_display_uses_the_selected_reference_and_clears_at_hold():
    import numpy as np

    flight = LiveAutonomyFlight("forest_l2_medium", rolling_curve=True)
    assert flight.configuration_sha256 != LiveAutonomyFlight(
        "forest_l2_medium", rolling_straight=True
    ).configuration_sha256
    with pytest.raises(ValueError, match="preset"):
        LiveAutonomyFlight("forest_l2_medium", rolling_curve=True,
                           mission_task=MissionTask(((5., 0., 2.5),)))
    controls = np.array([[0, 0, 2.5], [.1, 0, 2.5], [.2, 0, 2.5],
                         [.5, .5, 2.5], [.5, .5, 2.5], [.5, .5, 2.5]])
    segment = CurveSegment(10., 7., controls)
    nav = SimpleNamespace(curve_commits=1, rolling_commits=2, rolling_attempts=3,
                          active_curve_proof={"certificate_sha256": "a" * 64})
    reference = SimpleNamespace(at=lambda t: (
        segment if t < segment.end_s else SimpleNamespace(phase="HOVER"), None
    ))
    flight.mission = SimpleNamespace(navigator=nav, coordinator=SimpleNamespace(reference=reference))
    display = flight.rolling_display(11.)
    assert display["status"] == "CURVE_SEGMENT"
    assert (display["curve_commits"], display["straight_commits"]) == (1, 1)
    selected = display["selected_reference"]
    assert selected["certificate_sha256"] == "a" * 64
    points = np.array(selected["points_enu_m"]).reshape(-1, 3)
    np.testing.assert_array_equal(points[[0, -1]], controls[[0, -1]])
    np.testing.assert_array_equal(points[12], segment.evaluate(13.5).position_ref_world_m)
    assert flight.rolling_display(17.)["selected_reference"] is None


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


def test_speed_preset_is_explicit_l1_and_has_its_own_identity():
    speed = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True)
    assert speed.rolling_curve and speed.screened_clearance
    assert speed.case["start_m"] == [-3., 0., 2.5]
    assert speed.task.waypoints == ((3., 0., 2.5),)
    display = speed.rolling_display(.001)
    assert display["reference_speed_mps"] == 1.
    assert display["model"] == "OBSERVED_CURVE_SPEED_100_EXPERIMENT_V1"
    assert speed.configuration_sha256 != LiveAutonomyFlight("forest_l2_medium", rolling_curve=True).configuration_sha256


def test_speed_preset_rejects_incompatible_modes_and_custom_route():
    with pytest.raises(ValueError, match="L1"):
        LiveAutonomyFlight("forest_l2_medium", curve_speed_100=True)
    with pytest.raises(ValueError, match="single"):
        LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, rolling_curve=True)
    with pytest.raises(ValueError, match="preset"):
        LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True,
                           mission_task=MissionTask(((3., 0., 2.5),)))
