"""Transaction rejection, snapshot isolation and real process/plant overlap."""

import time
from concurrent.futures import Future
from types import SimpleNamespace

import numpy as np
import pytest

from core.mixer import rotor_positions_body_m
from core.motor import hover_rotor_speed_squared_radps2
from core.params import load_params
from core.state import stationary_state
from navigation.async_curve import AsyncCurveNavigator, conflicts, proof_identity
from navigation.async_curve_worker import ProposalProcess, capture_map, restore_map, seal_protocol
from navigation.batched_view_map import BatchedViewObservedMap
from navigation.curve_certificate import make_curve
from navigation.runtime_curve import PreparedCurve
from navigation.unknown import navigator_settings
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def test_observed_snapshot_isolated_and_prohibits_truth_boxes():
    from tools.accept_depth_batch import make_mission

    mission = make_mission("baseline")
    protocol = navigator_settings(mission.protocol)
    space = BatchedViewObservedMap(protocol)
    space.spheres.append((np.array([1.0, 2.0, 3.0]), 1.0))
    data = capture_map(space, mission.protocol)
    restored = restore_map(data)
    again = restore_map(data)
    space.spheres[0][0][:] = 100.0
    assert np.array_equal(restored.spheres[0][0], [1.0, 2.0, 3.0])
    restored.spheres[0][0][:] = 200.0
    assert np.array_equal(again.spheres[0][0], [1.0, 2.0, 3.0])
    with pytest.raises(ValueError, match="read-only"):
        restored.rays[0, 0] = 0.0
    space.boxes = (SimpleNamespace(id="truth-tree"),)
    with pytest.raises(ValueError, match="truth"):
        capture_map(space, protocol)


@pytest.mark.parametrize("reason", ["identity", "expired", "binding", "missed_start"])
def test_invalid_results_leave_prior_plan_unchanged(reason):
    nav = object.__new__(AsyncCurveNavigator)
    previous = object()
    nav.plan = SimpleNamespace(current=previous)
    nav.active_curve_proof = {"certificate_sha256": "old"}
    nav.async_rejections = 0
    events = []
    nav.event = events.append
    request = {
        "request_id": "id",
        "snapshot_sha256": "map",
        "prior_sha256": "old",
        "join_s": 0.2,
        "deadline_wall": time.perf_counter() + 10.0,
    }
    future = Future()
    future.set_result({**request, "request_id": "wrong"})
    nav.transaction = {
        "request": request,
        "previous": previous,
        "step": 0,
        "future": future,
        "result": None,
        "join_step": 200,
        "hits": [],
    }
    nav._binding = lambda previous, identity: reason != "binding"
    if reason == "expired":
        request["deadline_wall"] = 0.0
    if reason == "missed_start":
        nav.transaction["result"] = {
            "proof": {"center_low_enu_m": [0.0, 0.0, 0.0], "center_high_enu_m": [1.0, 1.0, 1.0]}
        }
    nav.map = SimpleNamespace(radius=1.2, margin=0.1)
    index = 210 if reason == "missed_start" else 10
    nav._poll(SimpleNamespace(step_index=index, time_s=index * 0.001), None)
    assert nav.transaction is None and nav.plan.current is previous
    assert nav.active_curve_proof["certificate_sha256"] == "old"
    assert events[-1]["kind"] == "async_rejected"


def test_new_hit_conflicts_with_all_certified_spans():
    proof = {
        "span_certificates": [
            {"center_low_enu_m": [0.0, 0.0, 0.0], "center_high_enu_m": [1.0, 1.0, 1.0]}
        ]
    }
    assert conflicts(proof, np.array([[0.5, 0.5, 0.5]]), 0.2)
    assert not conflicts(proof, np.array([[3.0, 3.0, 3.0]]), 0.2)


@pytest.mark.parametrize("outcome", ["activate", "new_hit", "tracking", "stop_bound"])
def test_future_candidate_requires_exact_boundary_and_revalidation(tmp_path, outcome):
    nav = object.__new__(AsyncCurveNavigator)
    previous = PreparedCurve(0.0, 4.0, np.array([[i / 5, 0.0, 2.5] for i in range(6)]))
    curve = make_curve(previous.evaluate(0.2), 0.2, np.array([2.0, 0.5, 2.5]), 4.0)
    limits = {"speed_mps": 10.0, "acceleration_mps2": 10.0, "jerk_mps3": 10.0}
    proof = {
        "accepted": True,
        "start_s": 0.2,
        "duration_s": 4.0,
        "stop_duration_s": 3.25,
        "controls_enu_m": curve.controls.tolist(),
        "map_revision": 7,
        "frame_sequences": [1],
        "original_envelope_radius_m": 1.2,
        "motion_bounds": limits,
        "brake_family_bounds": limits,
        "center_low_enu_m": [0.0, 0.0, 2.5],
        "center_high_enu_m": [2.0, 0.5, 2.5],
    }
    proof["certificate_sha256"] = proof_identity(proof)
    request = {
        "request_id": "id",
        "snapshot_sha256": "map",
        "prior_sha256": "old",
        "join_s": 0.2,
        "deadline_wall": time.perf_counter() + 10.0,
        "map_revision": 7,
        "frame_sequences": [1],
        "target": [2.0, 0.5, 2.5],
    }
    future = Future()
    future.set_result(
        {
            **request,
            "accepted": True,
            "proof": proof,
            "path": [[2.0, 0.5, 2.5]],
            "stop_bound_m": 3.0 if outcome == "stop_bound" else 1.0,
        }
    )
    nav.transaction = {
        "request": request,
        "previous": previous,
        "step": 0,
        "control": 0,
        "future": future,
        "result": None,
        "join_step": 200,
        "hits": [],
        "started": time.perf_counter(),
    }
    nav.plan = SimpleNamespace(current=previous, limits=limits, segments=[], time=1.0)
    nav.stop_s, nav.async_role = 3.25, "nominal"
    nav.protocol = {"tracking_budget_m": 0.1}
    nav.runway = {"stop_distance_m": 2.05}
    nav.sight = {"active_planning_budget_s": 0.1}
    nav.settings = {"maximum_executed_path_m": 20.0}
    nav.active_curve_proof = {"certificate_sha256": "old"}
    nav._binding = lambda previous, identity: True
    nav._tracking = lambda state, reference: outcome != "tracking"
    nav._front_allows = lambda *args: True
    nav.map = SimpleNamespace(radius=1.2, margin=0.1, spheres=[], revision=7)
    nav.async_rejections = 0
    nav.async_control_boundaries = 5
    nav.proposal_directory = tmp_path
    nav.executed_reference_length = 1.0
    nav.committed_points, nav.visits = [], {}
    for name in (
        "plans",
        "replans",
        "rolling_commits",
        "curve_commits",
        "active_splices",
        "chain",
        "maximum_chain",
        "scene_revision",
        "maximum_planning_wall_s",
    ):
        setattr(nav, name, 0)
    nav.source = "ESTIMATED"
    events = []
    nav.event = events.append
    nav._poll(SimpleNamespace(step_index=50, time_s=0.05), None)
    assert nav.plan.current is previous and nav.active_curve_proof["certificate_sha256"] == "old"
    if outcome == "stop_bound":
        assert nav.transaction is None and events[-1]["reason"] == "PROOF_IDENTITY"
        return
    assert events[-1]["kind"] == "async_candidate_armed"
    if outcome == "new_hit":
        nav.transaction["hits"].append(np.array([[100.0, 0.0, 2.5]]))
        nav._poll(SimpleNamespace(step_index=100, time_s=0.1), None)
        assert nav.transaction["checked_hit_batches"] == 1
        nav.transaction["hits"].append(np.array([[1.0, 0.0, 2.5]]))
    state = stationary_state(altitude_m=2.5)
    nav._poll(SimpleNamespace(step_index=200, time_s=0.2), state)
    assert nav.transaction is None
    if outcome == "activate":
        assert nav.plan.current is not previous and nav.plan.current.start_s == 0.2
        assert nav.active_curve_proof is proof and nav.active_splices == 1
        assert len(nav.map.spheres) == 1
        assert events[-1]["physics_steps_advanced"] == 200
        assert not events[-1]["derived_chord_certificate"]
    else:
        assert nav.plan.current is previous and nav.active_splices == 0
        assert events[-1]["reason"] == (
            "NEW_OBSERVATION_CONTRADICTION"
            if outcome == "new_hit"
            else "ACTIVATION_STATE_OR_FORWARD_GATE"
        )


@pytest.mark.parametrize("parallel_spans", [False, True])
def test_real_plant_advances_during_late_process_proposal(parallel_spans):
    params = load_params("configs/quad_params.yaml")
    command = RotorCommand(np.full(4, hover_rotor_speed_squared_radps2(params)))
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        initial_rotor_state=RotorState.from_command(command),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )
    counts = {"sensor": 0, "control": 0}

    def sensor(step, committed, held):
        counts["sensor"] += 1
        return None

    def control(step, observation):
        counts["control"] += 1
        return command

    hooks = SchedulerHooks(
        on_sensor_context=sensor,
        on_control=control,
        on_plant_input=plant.advance_input,
        on_dynamics=plant.state_derivative,
    )
    broker = ProposalProcess(parallel_spans=parallel_spans)
    try:
        future = broker.submit(
            {
                "request_id": "late",
                "snapshot_sha256": "none",
                "prior_sha256": "old",
                "join_s": 0.2,
                "deadline_wall": time.perf_counter() + 0.04,
                "test_delay_s": 0.15,
            }
        )
        runner = SimulationRunner(integrator=RungeKutta4Integrator())
        records = []
        for record in runner.iter_steps(
            spec=SimulationSpec(
                dt_physics_s=0.001, dt_sensor_s=0.005, dt_control_s=0.01, duration_s=1.0
            ),
            initial_state=stationary_state(altitude_m=2.0).as_vector(),
            hooks=hooks,
            initial_plant_input=plant.initial_input(),
        ):
            records.append(record)
            if future.done():
                break
        assert future.result(timeout=1)["reason"] == "WORKER_DEADLINE"
        assert len(records) > 20 and counts["sensor"] > 2 and counts["control"] > 1
    finally:
        broker.close()


def test_parallel_spans_retain_exact_serial_certificate():
    from navigation.async_curve_spans import SpanCertifiers
    from navigation.curve_runway_limited import split_runway_proof
    from tools.accept_depth_batch import make_mission

    mission = make_mission("baseline")
    space = BatchedViewObservedMap(navigator_settings(mission.protocol))
    # An explicit free-space test fixture, unrelated to any flight/world geometry.
    space.spheres.append((np.array([0.0, 0.0, 2.5]), 5.0))
    curve = PreparedCurve(1.0, 8.0, [[0.0, 0.0, 2.5]] * 3 + [[1.0, 0.5, 2.5]] * 3)
    limits = {"speed_mps": 1.0, "acceleration_mps2": 0.485, "jerk_mps3": 0.99}
    args = (curve, 3.25, limits, 7, 2)
    serial = split_runway_proof(space, *args, time.perf_counter() + 10.0)
    assert serial["accepted"]
    pool = SpanCertifiers(warm_protocol=seal_protocol(mission.protocol))
    try:
        parallel = pool.proof(
            capture_map(space, mission.protocol), *args, time.perf_counter() + 10.0
        )
        assert {k: v for k, v in serial.items() if k != "wall_s"} == {
            k: v for k, v in parallel.items() if k != "wall_s"
        }
        expired = pool.proof(capture_map(space, mission.protocol), *args, time.perf_counter() - 1.0)
        assert not expired["accepted"]
    finally:
        pool.close()
