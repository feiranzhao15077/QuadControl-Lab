"""Persist deterministic-repeat and contact-convergence evidence for Phase 2."""

from __future__ import annotations

import hashlib
import json
import uuid

import numpy as np

from core.mixer import rotor_positions_body_m
from core.params import load_params
from core.state import QuadState, stationary_state
from navigation.benchmark import ROOT, configuration, run_scenario
from navigation.ground import CompliantGround
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from visualization.journal import source_snapshot


def contact_drop(dt: float, config: dict, output):
    protocol, _ = configuration("vertical_takeoff_land")
    params = load_params(ROOT / "configs/quad_params.yaml")
    ground = CompliantGround(protocol["ground"], params.body.mass_kg)
    command = RotorCommand(np.zeros(params.frame.rotor_count))
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=protocol["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(command),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=ground,
    )
    runner = SimulationRunner(integrator=RungeKutta4Integrator())
    states = []
    penetration = []
    hooks = SchedulerHooks(
        on_dynamics=plant.state_derivative,
        on_control=lambda step, payload: command,
        on_plant_input=plant.advance_input,
    )
    for outcome in runner.iter_steps(
        spec=SimulationSpec(
            dt_physics_s=dt,
            dt_control_s=0.01,
            dt_sensor_s=0.01,
            duration_s=config["drop_duration_s"],
        ),
        initial_state=stationary_state(altitude_m=config["drop_initial_com_height_m"]).as_vector(),
        hooks=hooks,
    ):
        states.append(outcome.state)
        penetration.append(float(ground.contact(QuadState.from_vector(outcome.state))[0].max()))
    array = np.stack(states)
    np.savez_compressed(output, states=array, penetration=penetration, dt_s=dt)
    return array, max(penetration)


def main():
    config_path = ROOT / "configs/autonomy/phase2_contact_validation.json"
    config = json.loads(config_path.read_text())
    output = ROOT / "results/autonomy/phase2" / ("validation-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    print(json.dumps({"evidence": str(output)}), flush=True)
    report = {
        "status": "RUNNING",
        "protocol": config,
        "protocol_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
    }
    try:
        repeats = [
            run_scenario(
                config["repeat_scenario"],
                output_root=output / "repeats",
                duration_override=config["repeat_duration_s"],
            )
            for _ in range(2)
        ]
        report["repeat"] = {
            "run_ids": [r["run_id"] for r in repeats],
            "bit_identical": repeats[0]["state_sha256"] == repeats[1]["state_sha256"],
            "state_sha256": repeats[0]["state_sha256"],
        }
        assert report["repeat"]["bit_identical"]
        # Trace invariants are read from actual controller calls, not simulated counters.
        controls = [
            json.loads(line)
            for line in (output / "repeats" / repeats[0]["run_id"] / "controls.jsonl")
            .read_text()
            .splitlines()
        ]
        assert len(controls) == 200
        assert all(row["inner_cycle"] == index for index, row in enumerate(controls))
        assert all(row["outer_cycle"] == index // 5 + 1 for index, row in enumerate(controls))
        assert all(
            row["source"] == "IDEAL_BENCHMARK" and row["time_s"] == row["observation_timestamp_s"]
            for row in controls
        )
        report["scheduling"] = {
            "inner_calls": 200,
            "outer_calls": 40,
            "source_and_timestamp": "PASS",
        }
        coarse, coarse_peak = contact_drop(config["coarse_dt_s"], config, output / "coarse.npz")
        fine, fine_peak = contact_drop(config["fine_dt_s"], config, output / "fine.npz")
        matched = fine[1::2]
        result = {
            "maximum_matched_position_difference_m": float(
                np.linalg.norm(coarse[:, :3] - matched[:, :3], axis=1).max()
            ),
            "maximum_peak_penetration_difference_m": abs(coarse_peak - fine_peak),
            "maximum_final_position_difference_m": float(
                np.linalg.norm(coarse[-1, :3] - fine[-1, :3])
            ),
            "coarse_peak_penetration_m": coarse_peak,
            "fine_peak_penetration_m": fine_peak,
        }
        report["contact_convergence"] = result
        assert all(result[key] <= config[key] for key in config if key.startswith("maximum_"))
        report["status"] = "PASS"
    except BaseException as error:
        report.update(status="FAIL", reason=repr(error))
        raise
    finally:
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "source"}), flush=True)


if __name__ == "__main__":
    main()
