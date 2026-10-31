"""Prestart sanity admission and cumulative observed-only goal switching."""

import copy
import math
import queue
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.operator_task import SCHEMA, MissionTask, OperatorCoordinator, validate_task
from navigation.reference import Segment
from visualization.__main__ import ResetRun, ViewerSession
from visualization.live_autonomy import LiveAutonomyFlight
from visualization.protocol import SCHEMA as VIEWER_SCHEMA
from visualization.protocol import PoseSample


def payload(*points):
    return {"schema": SCHEMA, "waypoints": [{"position_enu_m": list(p)} for p in points]}


def test_ordered_task_digest_and_normalization_are_deterministic():
    raw = payload((-4, 0, 2.5), (-5, 0, 2.5))
    task = validate_task(raw, start=(-5, 0, 2.5))
    assert task.waypoints == ((-4.0, 0.0, 2.5), (-5.0, 0.0, 2.5))
    assert task.sha256 == validate_task(copy.deepcopy(raw), start=(-5, 0, 2.5)).sha256
    raw["waypoints"][0]["position_enu_m"][0] = 7
    assert task.waypoints[0][0] == -4


@pytest.mark.parametrize("raw,code", [
    ({}, "TASK_FIELDS"),
    ({"schema": "wrong", "waypoints": []}, "TASK_SCHEMA"),
    (payload(), "TASK_COUNT"),
    (payload(*[(0, 0, 2.5)] * 5), "TASK_COUNT"),
    ({**payload((5, 0, 2.5)), "speed": 100}, "TASK_FIELDS"),
    (payload((True, 0, 2.5)), "WAYPOINT_FINITE"),
    (payload((math.nan, 0, 2.5)), "WAYPOINT_FINITE"),
    (payload((math.inf, 0, 2.5)), "WAYPOINT_FINITE"),
    (payload((9, 0, 2.5)), "TASK_GEOFENCE"),
    (payload((5, 0, 3)), "TASK_HEIGHT"),
    (payload((5.1, 0, 2.5)), "TASK_GRID"),
    (payload((-5, 0, 2.5)), "TASK_DUPLICATE"),
    (payload((-4, 0, 2.5), (-4, 0, 2.5)), "TASK_DUPLICATE"),
    (payload((-4.5, 0, 2.5)), "TASK_LENGTH"),
    (payload((8, 8, 2.5), (-8, -8, 2.5)), "TASK_LENGTH"),
])
def test_invalid_payload_never_becomes_a_task(raw, code):
    with pytest.raises(ValueError, match=code):
        validate_task(raw, start=(-5, 0, 2.5))


def test_sanity_admission_does_not_consult_truth_obstacles_or_claim_reachability():
    # The validator has only start/limits, not a World, sensor or obstacle handle.
    task = validate_task(payload((0, 0, 2.5)), start=(-5, 0, 2.5))
    assert task.waypoints == ((0.0, 0.0, 2.5),)
    flight = LiveAutonomyFlight("forest_l2_medium", mission_task=task)
    info = flight.task_display(False)
    assert info["source"] == "OPERATOR_PRESTART"
    assert "STILL_REQUIRE_OBSERVED_CERTIFICATION" in info["admission"]


def session():
    replies = []
    server = SimpleNamespace(commands=queue.Queue(), reply=lambda c, a: replies.append(a.copy()))
    args = SimpleNamespace(source=None, autoplay=False, live_mission="forest_l2_medium",
                           attitude_step=False)
    viewer = ViewerSession(args, server)
    viewer.live_flight = LiveAutonomyFlight("forest_l2_medium")
    viewer.current = PoseSample(
        1, .001, (-5, 0, .118), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), "ESTIMATED",
        scenario_id="forest_l2_medium", mission_state="READY", reference_enu_m=(-5, 0, .118),
    )
    viewer.run_id = "active"
    viewer.publish = lambda: None
    return viewer, replies


def send(viewer, **changes):
    command = {
        "schema": VIEWER_SCHEMA, "kind": "command", "action": "set_mission",
        "run_id": "active", "request_id": "operator-request",
        "expected_task_sha256": viewer.live_flight.task.sha256,
        "mission": payload((-4, 0, 2.5), (-5, 0, 2.5)), **changes,
    }
    viewer.server.commands.put(SimpleNamespace(message=command))
    viewer.commands()


def test_apply_queues_one_fresh_task_and_duplicate_does_not_repeat_replacement():
    viewer, replies = session()
    previous = viewer.live_flight
    with pytest.raises(ResetRun, match="operator task"):
        send(viewer)
    selected = viewer._pending_flight
    assert viewer.live_flight is previous  # Applied only after the old journal closes.
    assert selected.task.waypoints == ((-4.0, 0.0, 2.5), (-5.0, 0.0, 2.5))
    assert selected.source_request_id == "operator-request"
    assert replies[0]["accepted"] and replies[0]["outcome"] == "QUEUED_NEW_PRESTART_RUN"
    send(viewer)
    assert viewer._pending_flight is selected and replies[0] == replies[1]


@pytest.mark.parametrize("kind", ["old_run", "old_task", "running", "started_paused", "invalid"])
def test_invalid_or_late_apply_leaves_the_active_flight_untouched(kind):
    viewer, replies = session()
    changes = {}
    if kind == "old_run":
        changes["run_id"] = "retired"
    elif kind == "old_task":
        changes["expected_task_sha256"] = "0" * 64
    elif kind == "running":
        viewer.paused = False
    elif kind == "started_paused":
        viewer._mission_started = True
    else:
        changes["mission"] = payload((99, 0, 2.5))
    previous = viewer.live_flight
    send(viewer, **changes)
    assert not replies[-1]["accepted"]
    assert viewer.live_flight is previous and viewer._pending_flight is None


def test_waypoint_switch_preserves_map_certificates_time_and_path_budgets():
    task = MissionTask(((-4.0, 0.0, 2.5), (-5.0, 0.0, 2.5)))
    plan = SimpleNamespace(
        time=450, arrivals=[(math.inf, np.array(task.waypoints[-1]))],
        current=Segment(0, 450, np.array([-5., 0, 2.5]), np.array([-5., 0, 2.5]), "READY"),
        hold=Segment(0, 450, np.array([-5., 0, 2.5]), np.array([-5., 0, 2.5]), "HOVER"),
    )
    nav = SimpleNamespace(source="ESTIMATED", plan=plan, map=object(),
                          executed_reference_length=7.0, plans=9, frames=50,
                          committed_points=[[-5, 0, 2.5]], scene_revision=0)
    coordinator = OperatorCoordinator(nav, {}, np.array([-5., 0, .118]), .1, task)
    original_map = nav.map
    coordinator.state, coordinator.cruising = "HOVER", True
    plan.hold = Segment(50, 450, np.array(task.waypoints[0]), np.array(task.waypoints[0]), "HOVER")
    state = SimpleNamespace(position_world_m=np.array(task.waypoints[0]),
                            velocity_world_mps=np.zeros(3))
    coordinator.goal_reached(SimpleNamespace(time_s=53), state)
    assert coordinator.target_index == 1 and len(coordinator.reached) == 1
    np.testing.assert_array_equal(nav.plan.goal, task.waypoints[1])
    assert nav.map is original_map and nav.executed_reference_length == 7
    assert nav.plans == 9 and nav.frames == 50 and nav.plan.time == 450
    assert coordinator.state == "HOVER" and nav.status == "REPLAN"
