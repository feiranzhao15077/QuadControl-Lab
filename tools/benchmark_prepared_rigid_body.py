"""Paired RK4 and IMU replay under recorded states and held rotor commands."""

import argparse
import hashlib
from pathlib import Path
import time
from types import SimpleNamespace
import uuid
import traceback

import numpy as np

from core.mixer import rotor_positions_body_m
from core.params import load_params
from navigation.ground import CompliantGround
from navigation.sensing import EstimatedNavigationStream
from simulation.dynamics import RigidBodyDynamics
from simulation.dynamics.prepared import PreparedRigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.benchmark_shared_rk_stage import inputs


def measure(mode, manifest, output, corpus, iteration):
    source = read(manifest)
    options = source["protocol"]
    params = load_params(Path("configs/quad_params.yaml"))
    ground = CompliantGround(options["ground"], params.body.mass_kg, cache_airborne=True)
    dynamics = PreparedRigidBodyDynamics(params) if mode == "prepared" else RigidBodyDynamics()
    plant = SimulationPlant(
        params=params, rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=options["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(corpus[0][2]),
        rotor_positions_body_m=rotor_positions_body_m(params), dynamics=dynamics, environment=ground,
        prepared_rotor_wrench=True, compact_stage_state=True,
    )
    integration = RungeKutta4Integrator()
    folder = output / f"{iteration:02d}-{mode}"
    folder.mkdir()
    sensing = EstimatedNavigationStream(
        plant=plant, environment=ground, protocol=source["estimated_protocol"], params=params,
        journal=SimpleNamespace(path=folder, event=lambda event: None, manifest={}), share_rk_stage=True,
    )
    digest = hashlib.sha256()
    elapsed = 0
    try:
        for step, state, command in corpus:
            held = plant.advance_input(step, state, command)
            started = time.perf_counter_ns()
            result = integration.step(derivative=lambda vector:sensing.dynamics(step, vector, held),
                                      state=state, dt_s=.001)
            elapsed += time.perf_counter_ns() - started
            digest.update(result.state.tobytes())
            digest.update(sensing.delta_velocity.tobytes())
            digest.update(sensing.delta_angle.tobytes())
    finally:
        sensing.close()
    return dict(mode=mode, us_per_rk4_imu_step=elapsed / len(corpus) / 1000, state_imu_sha256=digest.hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    record = read(root / "results/autonomy/curve_speed_100_sparse_original_start_summary.json")["manifest"]
    manifest = Path(record["path"])
    assert sha(manifest) == record["sha256"]
    out = args.output_root / ("prepared-rigid-replay-" + uuid.uuid4().hex)
    out.mkdir()
    corpus = inputs(manifest)
    assert len(corpus) > 100
    results = []
    try:
        for i, mode in enumerate(("baseline", "prepared", "prepared", "baseline") * 3):
            results.append(measure(mode, manifest, out, corpus, i))
    except Exception:
        write(out / "partial-results.json", results)
        (out / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    assert len({r["state_imu_sha256"] for r in results}) == 1
    medians = {mode:float(np.median([r["us_per_rk4_imu_step"] for r in results if r["mode"] == mode]))
               for mode in ("baseline", "prepared")}
    write(out / "result.json", dict(scope="Recorded single-step RK4 and IMU replay, not a flight.",
                                     reference=record, samples=len(corpus), results=results,
                                     median_us=medians, speedup=medians["baseline"] / medians["prepared"]))
    print(out, flush=True)
    print(medians, flush=True)


if __name__ == "__main__":
    main()
