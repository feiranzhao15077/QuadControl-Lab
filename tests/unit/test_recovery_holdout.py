"""Independent landing scenes preserve the prior numerical and feedback contracts."""

import json

import numpy as np
import pytest

from core.state import QuadState
from navigation.forest import canonical
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.observed_map import ObservedMap
from navigation.recovery_holdout import SPEC, build_scene, configuration, preflight, run_case
from navigation.recovery_landing import configuration as prior_configuration
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def test_new_scenes_are_reproducible_disjoint_from_development_and_each_other():
    spec = json.loads(SPEC.read_text())
    _, _, _, _, old = prior_configuration("landing_seed1")
    assert len({s["geometry_sha256"] for s in spec["scenes"]}) == 3
    assert old["geometry_sha256"] not in {s["geometry_sha256"] for s in spec["scenes"]}
    for scene in spec["scenes"]:
        assert canonical(
            build_scene(scene["id"], scene["seed"], scene["start_m"], scene["goal_m"])
        ) == canonical(scene)
        assert len(scene["trees"]) == 17 and len(scene["obstacles"]) == 68


def test_only_declared_scenario_time_and_noise_realization_change():
    _, _, prior, _, _ = prior_configuration("landing_seed1")
    spec = json.loads(SPEC.read_text())
    allowed = {
        "protocol_id",
        "forest_spec_sha256",
        "reachable",
        "recovery_landing_task",
        "independent_landing_protocol_sha256",
        "position_transport",
        "measurement_noise",
        "position_recovery",
        "guarded_forest",
        "independent_landing_scene_id",
    }
    assert len(spec["tasks"]) == 7
    for task in spec["tasks"]:
        _, _, p, _, _ = configuration(task["id"])
        for key in set(p) | set(prior):
            if key not in allowed:
                assert p[key] == prior[key]
        for key, changed in (
            ("position_transport", "start_s"),
            ("measurement_noise", "seed"),
            ("position_recovery", "backup_seed"),
            ("guarded_forest", "geometry_sha256"),
        ):
            assert {k: v for k, v in p[key].items() if k != changed} == {
                k: v for k, v in prior[key].items() if k != changed
            }
    first, repeat = configuration("holdout_1_40")[2], configuration("holdout_1_40_repeat")[2]
    first.pop("recovery_landing_task")
    repeat.pop("recovery_landing_task")
    assert first == repeat


def test_post_campaign_preflight_identifies_invalid_frozen_diagonal_inputs():
    tasks = json.loads(SPEC.read_text())["tasks"]
    rejected = {t["id"]: preflight(t["id"]) for t in tasks if preflight(t["id"])}
    assert set(rejected) == {"holdout_3_40", "holdout_3_57"}
    assert all(len(errors) == 2 for errors in rejected.values())


def test_invalid_frozen_scene_never_launches_plant_or_creates_output(tmp_path, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("Off-lattice scene must not launch physical simulation")

    monkeypatch.setattr("navigation.recovery_holdout.run_scenario", forbidden)
    with pytest.raises(ValueError, match="OFF_PLANNING_LATTICE"):
        run_case("holdout_3_40", tmp_path)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("case_id", ["holdout_1_40", "holdout_2_40", "holdout_3_40"])
def test_new_ground_starts_admitted_by_measured_bootstrap_only(case_id):
    _, _, protocol, case, _ = configuration(case_id)
    world = World(case, protocol)
    sensor = SupportPlaneFilteredDepth(world, protocol["sensor"], -10.0)
    mapping = ObservedMap(protocol)
    position = np.array(case["start_m"])
    position[2] = 0.118
    state = QuadState(position, np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3))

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
    assert mapping.bootstrap(protocol["navigation"])
    assert mapping.certify(position, case["start_m"], 7)[0]
