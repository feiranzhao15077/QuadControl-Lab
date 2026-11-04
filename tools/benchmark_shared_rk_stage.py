"""Controlled component replay using historical committed states and rotor commands."""

import argparse
import csv
import hashlib
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.mixer import rotor_positions_body_m
from core.params import load_params
from navigation.ground import CompliantGround
from navigation.sensing import EstimatedNavigationStream
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant
from tools.accept_rolling import read, rows, sha


def inputs(path):
    commands = {}
    control = (r for r in rows(path.with_name("controls.jsonl")) if r["armed"])
    for ordinal, record in enumerate(control):
        if ordinal % 23 == 0:
            index = round(record["time_s"] * 1000)
            commands[index] = RotorCommand(np.array(record["rotor_command_radps2"]))
    columns = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        return [(SimulationStep(index, index*.001, .001),
                 np.array([float(row[key]) for key in columns]), commands[index])
                for row in csv.DictReader(stream)
                if (index := int(row["state_index"])) in commands]


def trial(mode, path, output, corpus, iteration):
    source = read(path)
    opts = source["protocol"]
    params = load_params(Path("configs/quad_params.yaml"))
    shared = mode == "shared"
    ground = CompliantGround(opts["ground"], params.body.mass_kg, cache_airborne=shared)
    plant = SimulationPlant(
        params=params, rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=opts["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(corpus[0][2]),
        rotor_positions_body_m=rotor_positions_body_m(params), dynamics=RigidBodyDynamics(),
        environment=ground, prepared_rotor_wrench=True, compact_stage_state=True,
    )
    integration = RungeKutta4Integrator()
    folder = output / f"{iteration:02d}-{mode}"
    folder.mkdir()
    sensing = EstimatedNavigationStream(
        plant=plant, environment=ground, protocol=source["estimated_protocol"], params=params,
        journal=SimpleNamespace(path=folder, event=lambda event: None, manifest={}),
        share_rk_stage=shared,
    )
    digest = hashlib.sha256()
    elapsed = 0
    try:
        for step, state, command in corpus:
            held = plant.advance_input(step, state, command)
            start = time.perf_counter_ns()
            outcome = integration.step(
                derivative=lambda vector: sensing.dynamics(step, vector, held),
                state=state, dt_s=.001,
            )
            elapsed += time.perf_counter_ns()-start
            assert sensing.last_integrated_index == step.step_index and not sensing.quadrature
            digest.update(outcome.state.tobytes())
            digest.update(sensing.delta_velocity.tobytes())
            digest.update(sensing.delta_angle.tobytes())
    finally:
        sensing.close()
    return {"mode": mode, "us_per_rk4_imu_step": elapsed / len(corpus) / 1000,
            "state_and_imu_sha256": digest.hexdigest()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    corpus = inputs(args.manifest)
    assert len(corpus) > 500
    order = ("compact", "shared", "shared", "compact") * 3
    data = [trial(mode, args.manifest, args.output, corpus, i) for i, mode in enumerate(order)]
    assert len({r["state_and_imu_sha256"] for r in data}) == 1
    medians = {mode: float(np.median([r["us_per_rk4_imu_step"] for r in data if r["mode"] == mode]))
               for mode in set(order)}
    report = {"scope": "CONTROLLED_ONE_STEP_COMPONENT_REPLAY_NOT_A_FLIGHT",
              "reference_manifest": str(args.manifest), "reference_manifest_sha256": sha(args.manifest),
              "recorded_state_command_pairs": len(corpus), "paired_measurements": data,
              "median_us_per_step": medians, "median_speedup": medians["compact"]/medians["shared"]}
    (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()
