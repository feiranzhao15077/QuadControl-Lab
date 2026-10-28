"""Held-out input provenance, unchanged numerical settings and measured takeoff checks."""

import hashlib
import json

import numpy as np
import pytest

from core.state import QuadState
from navigation.forest import canonical
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.recovery_holdout import build_scene
from navigation.recovery_independent import ROOT, SPEC, configuration
from navigation.recovery_revision import EuclideanObservedMap
from navigation.recovery_revision import configuration as revision_configuration
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def test_unseen_inputs_and_complete_predeclared_catalogue():
    spec = json.loads(SPEC.read_text())
    prior = json.loads((ROOT / "configs/autonomy/recovery_revision_v1.json").read_text())
    assert len(spec["tasks"]) == 11 and len(spec["scenes"]) == 3
    assert not {s["seed"] for s in spec["scenes"]} & {s["seed"] for s in prior["scenes"]}
    assert not {t["noise_seed"] for t in spec["tasks"]} & {t["noise_seed"] for t in prior["tasks"]}
    for scene in spec["scenes"]:
        assert canonical(scene) == canonical(
            build_scene(scene["id"], scene["seed"], scene["start_m"], scene["goal_m"])
        )
        assert len(scene["trees"]) == 17 and len(scene["obstacles"]) == 68
    for task in spec["tasks"]:
        configuration(task["id"])
    first = configuration("independent_1_38")[2]
    repeated = configuration("independent_1_38_repeat")[2]
    first.pop("recovery_landing_task")
    repeated.pop("recovery_landing_task")
    assert first == repeated


def test_published_physical_model_and_all_numerical_gates_unchanged():
    spec = json.loads(SPEC.read_text())
    accepted = json.loads((ROOT / "results/autonomy/recovery_revision_summary.json").read_text())
    assert (
        spec["dependencies"]["navigation/recovery_revision.py"]
        == accepted["publication_source_sha256"]["navigation/recovery_revision.py"]
    )
    for name, digest in spec["dependencies"].items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest
    _, _, prior, _, _ = revision_configuration("revision_1_40")
    allowed = {
        "protocol_id",
        "reachable",
        "forest_spec_sha256",
        "recovery_landing_task",
        "recovery_independent_protocol_sha256",
        "position_transport",
        "measurement_noise",
        "position_recovery",
        "guarded_forest",
        "independent_landing_scene_id",
    }
    for task in spec["tasks"]:
        _, _, p, _, _ = configuration(task["id"])
        for key in set(prior) | set(p):
            if key not in allowed:
                assert p[key] == prior[key]
        for key, varying in [
            ("measurement_noise", {"seed"}),
            ("position_transport", {"start_s"}),
            ("position_recovery", {"backup_seed", "backup_dropout_start_s"}),
            ("guarded_forest", {"geometry_sha256"}),
        ]:
            assert {k: v for k, v in p[key].items() if k not in varying} == {
                k: v for k, v in prior[key].items() if k not in varying
            }


@pytest.mark.parametrize("case_id", ["independent_1_38", "independent_2_38", "independent_3_38"])
def test_declared_ground_start_admits_measured_takeoff(case_id):
    _, _, p, case, _ = configuration(case_id)
    world = World(case, p)
    sensor = SupportPlaneFilteredDepth(world, p["sensor"], -10.0)
    mapping = EuclideanObservedMap(p)
    position = np.array(case["start_m"])
    position[2] = 0.11803867
    state = QuadState(position, np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3))

    def observe(step, committed, held):
        mapping.update(sensor.sample(step, committed), state, "ESTIMATED")

    list(
        SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
            spec=SimulationSpec(
                dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=1.2
            ),
            initial_state=state.as_vector(),
            initial_plant_input=object(),
            hooks=SchedulerHooks(
                on_sensor_context=observe,
                on_dynamics=lambda step, vector, held: np.zeros(13),
                on_plant_input=lambda step, vector, command: object(),
            ),
        )
    )
    assert mapping.bootstrap(p["navigation"])
    assert mapping.certify(position, case["start_m"], 7)[0]
