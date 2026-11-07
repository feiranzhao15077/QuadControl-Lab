"""Production solve/admission and exact tail-to-lattice recovery, synthetic geometry."""

import copy
import hashlib
import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.async_curve import AsyncCurveNavigator
from navigation.curve_certificate import CurveSegment
from navigation.curve_runway_limited import split_runway_proof
from navigation.online import OnlineReference
from navigation.through_live import ThroughLiveNavigator, WorkerAdmittedLeg
from navigation.through_live_worker import solve
from navigation.through_runtime import ThroughRuntimePlan
from tools.accept_rolling import read
from tools.accept_through_curve_component import SPEC, fixture
from tools.audit_through_curve import verify


def solve_fixture(monkeypatch, deny_tail=False):
    from navigation import through_live_worker as worker

    spec = read(SPEC)
    space = fixture(spec)
    old = CurveSegment(0., 5., np.column_stack((np.linspace(0., 1., 6), np.zeros(6),
                                               np.full(6, 2.5))))
    calls = []

    class Spans:
        def proof(self, data, *args, **kwargs):
            calls.append(args[0])
            if deny_tail and len(calls) == 2:
                return {"accepted": False, "reason": "UNKNOWN_VOLUME"}
            return split_runway_proof(space, *args)

    monkeypatch.setattr(worker, "_SPANS", Spans())
    monkeypatch.setattr(worker, "restore_map", lambda data: space)
    monkeypatch.setattr(worker, "plan_path", lambda *args: {
        "points_enu_m": [[1., 0., 2.5], [1.5, 0., 2.5]],
        "lattice_path_enu_m": [[1., 0., 2.5], [1.5, 0., 2.5]]})
    request = {"request_id": "synthetic", "snapshot_sha256": hashlib.sha256(b"fixture").hexdigest(),
               "prior_sha256": "old", "join_s": .2, "map_bytes": b"fixture",
               "previous": {"start_s": old.start_s, "duration_s": old.duration_s,
                            "controls": old.controls}, "target": [1.5, 0., 2.5],
               "maximum_lookahead_m": 4., "planner": {}, "limits": spec["settings"]["limits"],
               "stop_s": 3.25, "tracking_budget_m": .1, "stop_distance_m": 2.05,
               "duration_trials": 32, "certificate_depth": 7, "split_depth": 2,
               "deadline_wall": time.perf_counter() + 2.,
               "terminal_velocity_mps": [8/13, 0., 0.], "map_revision": 7,
               "frame_sequences": []}
    settings = {"terminal_velocity_mps": [8/13, 0., 0.], "expected_stop_enu_m": [2.5, 0., 2.5]}
    return solve(request), request, settings, space, spec


def test_worker_produces_both_full_proofs_and_parent_binds_the_original_stop(monkeypatch):
    result, request, settings, space, spec = solve_fixture(monkeypatch)
    assert result["accepted"], result["reason"]
    leg = WorkerAdmittedLeg.admit(result["bundle"], request, settings, space)
    assert verify(space, leg.certificate, spec["settings"])["status"] == "PASS"
    np.testing.assert_allclose(leg.tail.end_m, [2.5, 0., 2.5], atol=1e-14)
    assert leg.valid() and leg.main.derivative(leg.main.end_s, 1)[0] > .6


def test_tail_proof_refusal_never_publishes_main_alone(monkeypatch):
    result, *_ = solve_fixture(monkeypatch, deny_tail=True)
    assert not result["accepted"] and result["reason"] == "TAIL_PROOF_UNKNOWN_VOLUME"
    assert "proof" not in result and "bundle" not in result


@pytest.mark.parametrize("damage", ["tail", "stop", "pose", "terminal"])
def test_parent_refuses_changed_tail_contract_before_arming(monkeypatch, damage):
    result, request, settings, space, _ = solve_fixture(monkeypatch)
    certificate = copy.deepcopy(result["bundle"])
    if damage == "tail":
        certificate["tail_controls_enu_m"][0][0] += .01
    elif damage == "stop":
        settings["expected_stop_enu_m"][0] += .01
    elif damage == "pose":
        request["map_revision"] += 1
    else:
        settings["terminal_velocity_mps"][0] += .01
    with pytest.raises(AssertionError):
        WorkerAdmittedLeg.admit(certificate, request, settings, space)


def test_completed_tail_restores_original_goal_and_ordinary_lattice_plan(monkeypatch):
    result, request, settings, space, _ = solve_fixture(monkeypatch)
    leg = WorkerAdmittedLeg.admit(result["bundle"], request, settings, space)
    nav = object.__new__(ThroughLiveNavigator)
    nav.source = "ESTIMATED"
    nav.event = lambda event: None
    nav.through_leg = leg
    nav.map = space
    nav.committed_points, nav.visits, nav.scene_revision = [], {}, 0
    plan = ThroughRuntimePlan(nav, leg, maximum_path_m=20.)
    plan.goal = np.array([0., 0., 2.5])
    plan.settings, plan.limits = {"maximum_duration_s": 450.}, request["limits"]
    nav.plan = plan
    monkeypatch.setattr(AsyncCurveNavigator, "control", lambda *args: None)
    nav.control(SimpleNamespace(time_s=leg.tail.end_s), None, "ESTIMATED")
    assert isinstance(nav.plan, OnlineReference)
    np.testing.assert_array_equal(nav.plan.goal, [0., 0., 2.5])
    np.testing.assert_allclose(nav.plan.current.end_m, [2.5, 0., 2.5], atol=1e-14)
    assert nav.through_leg is None and len(space.spheres) == 1


def test_real_mission_composition_keeps_one_broker_and_original_vertical_guard(monkeypatch):
    from navigation import through_live
    from navigation.curve_speed import VerticalLimitedCurveCoordinator
    from tools.accept_through_live import SPEC as LIVE_SPEC
    from tools.accept_through_live import make_mission

    brokers = []

    class Broker:
        def __init__(self, **kwargs):
            brokers.append(self)

        def close(self):
            pass

    monkeypatch.setattr(through_live, "ThroughProposalProcess", Broker)
    mission = make_mission(read(LIVE_SPEC), "nominal")
    reference = mission.reference(np.array(mission.case["start_m"]),
                                  {"ground": {"height_m": 0., "leg_height_m": .1}})
    assert len(brokers) == 1 and mission.navigator.broker is brokers[0]
    assert isinstance(mission.coordinator, VerticalLimitedCurveCoordinator)
    assert reference.owner is mission.coordinator
    assert mission.case["start_m"] == [-3., 0., 2.5]
    assert mission.case["goal_m"] == [3., 0., 2.5]
    assert mission.navigator.source == "ESTIMATED"
    assert not hasattr(mission.navigator, "world")
    mission.navigator.close()


def test_fault_source_audit_uses_control_records_without_assuming_success_metrics(tmp_path):
    from tools.audit_through_live import audit_sources

    path = tmp_path / "manifest.json"
    controls = path.with_name("controls.jsonl")
    controls.write_text(json.dumps({"source": "ESTIMATED"}) + "\n", encoding="utf-8")
    manifest = {"accepted_controller_sources": {"ESTIMATED": 1},
                "accepted_controller_count": 1, "metrics": {"exception": "intentional fault"}}
    assert audit_sources(path, manifest)["truth_fallback_count"] == 0
    controls.write_text(json.dumps({"source": "TRUTH"}) + "\n", encoding="utf-8")
    manifest["accepted_controller_sources"] = {"TRUTH": 1}
    with pytest.raises(AssertionError):
        audit_sources(path, manifest)
