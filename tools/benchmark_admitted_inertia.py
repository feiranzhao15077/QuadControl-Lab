"""Alternate recorded RK4/IMU component replays; this is not a flight."""

import argparse
import hashlib
import time
import traceback
import uuid
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from core.mixer import rotor_positions_body_m
from core.params import load_params
from navigation.ground import CompliantGround
from navigation.prepared_imu import PreparedNavigationStream
from simulation.dynamics.admitted_inertia import AdmittedDiagonalSolver, AdmittedInertiaDynamics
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
    prepared = True
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=options["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(corpus[0][2]),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=(
            AdmittedInertiaDynamics(params)
            if mode == "admitted"
            else PreparedRigidBodyDynamics(params)
        ),
        environment=ground,
        prepared_rotor_wrench=True,
        compact_stage_state=True,
        prepared_stage_state=prepared,
    )
    folder = output / f"{iteration:02d}-{mode}"
    folder.mkdir()
    stream_type = PreparedNavigationStream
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


def primitive(mode, matrix, vectors):
    solver = AdmittedDiagonalSolver(matrix)
    outputs = []
    start = time.perf_counter_ns()
    for rhs in vectors:
        outputs.append(
            solver(solver.matrix, rhs)
            if mode == "admitted"
            else np.linalg.solve(solver.matrix, rhs)
        )
    elapsed = time.perf_counter_ns() - start
    digest = hashlib.sha256(b"".join(value.tobytes() for value in outputs)).hexdigest()
    return {"mode": mode, "us_per_solve": elapsed / len(vectors) / 1000, "sha256": digest}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    spec_path = root / "configs/autonomy/inertia_solver_component_v5.json"
    spec = read(spec_path)
    for name, digest in spec["dependencies"].items():
        assert sha(root / name) == digest, name
    record = spec["reference"]
    manifest = Path(record["path"])
    assert sha(manifest) == record["sha256"]
    output = args.output_root / ("admitted-inertia-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(spec_path.read_bytes())
    write(output / "source.json", source_snapshot(root, output / "source.zip"))
    print(output, flush=True)
    results, primitive_results = [], []
    try:
        corpus = inputs(manifest)
        captured = []
        original_solve = np.linalg.solve

        def capture(matrix, rhs):
            assert matrix.shape == (3, 3) and rhs.shape == (3,)
            captured.append((matrix.copy(), rhs.copy()))
            return original_solve(matrix, rhs)

        with patch.object(np.linalg, "solve", capture):
            measure("baseline", manifest, output, corpus, -1)
        matrix = captured[0][0]
        assert all(np.array_equal(item[0], matrix) for item in captured)
        vectors = np.array([item[1] for item in captured])
        np.savez(output / "solver-inputs.npz", matrix=matrix, rhs=vectors)
        for index, mode in enumerate(spec["order"]):
            primitive_results.append(primitive(mode, matrix, vectors))
            results.append(measure(mode, manifest, output, corpus, index))
        assert len({r["state_imu_sha256"] for r in results}) == 1
        assert len({r["sha256"] for r in primitive_results}) == 1
        medians = {
            mode: float(np.median([r["us_per_rk4_imu_step"] for r in results if r["mode"] == mode]))
            for mode in set(spec["order"])
        }
        primitive_medians = {
            mode: float(
                np.median([r["us_per_solve"] for r in primitive_results if r["mode"] == mode])
            )
            for mode in set(spec["order"])
        }
        speedup = medians["baseline"] / medians["admitted"]
        primitive_speedup = primitive_medians["baseline"] / primitive_medians["admitted"]
        passed = (
            speedup >= spec["minimum_rk4_imu_speedup"]
            and primitive_speedup >= spec["required_primitive_speedup"]
        )
        write(
            output / "result.json",
            {
                "status": "PASS" if passed else "EXACT_NO_SPEEDUP_GATE",
                "samples": len(corpus),
                "solver_vectors": len(vectors),
                "rk4_results": results,
                "primitive_results": primitive_results,
                "median_us": medians,
                "speedup": speedup,
                "primitive_median_us": primitive_medians,
                "primitive_speedup": primitive_speedup,
            },
        )
        print(medians, speedup, primitive_medians, primitive_speedup, passed, flush=True)
    except BaseException:
        write(output / "partial-results.json", {"rk4": results, "primitive": primitive_results})
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
