"""Alternate recorded RK4/IMU component replays; this is not a flight."""

import argparse
import hashlib
import time
import traceback
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.mixer import rotor_positions_body_m
from core.params import load_params
from navigation.ground import CompliantGround
from navigation.prepared_imu import PreparedNavigationStream
from navigation.sensing import EstimatedNavigationStream
from simulation.dynamics.prepared import PreparedRigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.benchmark_shared_rk_stage import inputs
from visualization.journal import source_snapshot


def measure(mode, manifest, output, corpus, iteration):
    source = read(manifest)
    options = source["protocol"]
    params = load_params("configs/quad_params.yaml")
    ground = CompliantGround(options["ground"], params.body.mass_kg, cache_airborne=True)
    prepared = mode == "prepared"
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=options["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(corpus[0][2]),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=PreparedRigidBodyDynamics(params),
        environment=ground,
        prepared_rotor_wrench=True,
        compact_stage_state=True,
        prepared_stage_state=prepared,
    )
    folder = output / f"{iteration:02d}-{mode}"
    folder.mkdir()
    stream_type = PreparedNavigationStream if prepared else EstimatedNavigationStream
    sensing = stream_type(
        plant=plant,
        environment=ground,
        protocol=source["estimated_protocol"],
        params=params,
        journal=SimpleNamespace(path=folder, event=lambda event: None, manifest={}),
        share_rk_stage=True,
    )
    integrator = RungeKutta4Integrator()
    digest = hashlib.sha256()
    elapsed = 0
    try:
        for step, state, command in corpus:
            held = plant.advance_input(step, state, command)
            started = time.perf_counter_ns()
            outcome = integrator.step(
                derivative=lambda vector, current=step, value=held: sensing.dynamics(
                    current, vector, value
                ),
                state=state,
                dt_s=0.001,
            )
            elapsed += time.perf_counter_ns() - started
            for value in (outcome.state, sensing.delta_velocity, sensing.delta_angle):
                digest.update(value.tobytes())
    finally:
        sensing.close()
    return {
        "mode": mode,
        "us_per_rk4_imu_step": elapsed / len(corpus) / 1000,
        "state_imu_sha256": digest.hexdigest(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    record = read(root / "results/autonomy/curve_speed_100_sparse_original_start_summary.json")[
        "manifest"
    ]
    manifest = Path(record["path"])
    assert sha(manifest) == record["sha256"]
    output = args.output_root / ("prepared-state-imu-" + uuid.uuid4().hex)
    output.mkdir()
    order = ("baseline", "prepared", "prepared", "baseline") * 3
    write(
        output / "protocol.json",
        {
            "scope": __doc__,
            "reference": record,
            "order": order,
            "acceptance": "Every state and IMU digest must match before reporting speedup.",
        },
    )
    write(output / "source.json", source_snapshot(root, output / "source.zip"))
    corpus = inputs(manifest)
    results = []
    try:
        for iteration, mode in enumerate(order):
            results.append(measure(mode, manifest, output, corpus, iteration))
        assert len({r["state_imu_sha256"] for r in results}) == 1
        medians = {
            mode: float(np.median([r["us_per_rk4_imu_step"] for r in results if r["mode"] == mode]))
            for mode in set(order)
        }
        write(
            output / "result.json",
            {
                "status": "PASS",
                "scope": __doc__,
                "samples": len(corpus),
                "results": results,
                "median_us": medians,
                "speedup": medians["baseline"] / medians["prepared"],
            },
        )
    except BaseException:
        write(output / "partial-results.json", results)
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    print(output, flush=True)
    print(medians, flush=True)


if __name__ == "__main__":
    main()
