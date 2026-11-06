"""Paired actuator/context/ideal-IMU construction, not a simulated flight."""

import argparse
import hashlib
import time
import traceback
import uuid
from pathlib import Path

import numpy as np

from core.contracts import ObservationSource
from core.mixer import rotor_positions_body_m
from core.params import load_params
from navigation.ground import CompliantGround
from simulation.dynamics.prepared import PreparedRigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.runner.sensor_context import SensorContext
from simulation.scheduler import SchedulerHooks
from simulation.sensors import IdealImu
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.benchmark_shared_rk_stage import inputs
from tools.sensor_boundary_candidate import CandidateSensorContext, input_arrays
from visualization.journal import source_snapshot


def committed_corpus(vectors):
    """Issue genuine scheduler t0 tokens for recorded vectors outside the timed section."""
    result = []
    runner = SimulationRunner(integrator=RungeKutta4Integrator())
    spec = SimulationSpec(
        dt_physics_s=0.001, dt_sensor_s=0.001, dt_control_s=0.001, duration_s=0.001
    )
    hooks = SchedulerHooks(
        on_sensor_context=lambda step, committed, held: result.append(committed),
        on_dynamics=lambda step, vector, held: np.zeros(13),
    )
    for vector in vectors:
        tuple(
            runner.iter_steps(
                spec=spec, initial_state=vector, hooks=hooks, initial_plant_input=object()
            )
        )
    return result


def measure(mode, source, committed, acceleration, snapshots_per_sensor):
    from simulation.runner.assembly import PlantInput

    snapshot_type = PlantInput
    context_type = CandidateSensorContext if mode == "prepared_context" else SensorContext
    imu = IdealImu(gravity_mps2=9.80665, random_seed=20261106)
    digest = hashlib.sha256()
    elapsed = 0
    for state in committed:
        started = time.perf_counter_ns()
        for _ in range(snapshots_per_sensor):
            held = snapshot_type(source.rotor_step, source.rotor_forces, -1)
        context = context_type(
            0.0, 0, 0.001, state, held, acceleration, ObservationSource.ESTIMATED
        )
        packet = imu.sample(
            state=context.state, time_s=0.0, acceleration_world_mps2=context.acceleration_world_mps2
        )
        elapsed += time.perf_counter_ns() - started
        for value in (
            *input_arrays(context.previous_held_plant_input),
            context.state.as_vector(),
            context.previous_held_plant_input.rotor_step.state.rotor_speed_radps,
            packet.angular_velocity_body_radps,
            packet.specific_force_body_mps2,
        ):
            digest.update(value.tobytes())
    return {
        "mode": mode,
        "us_per_boundary": elapsed / len(committed) / 1000,
        "input_state_imu_sha256": digest.hexdigest(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--snapshots-per-sensor", type=int, default=5)
    args = parser.parse_args()
    if args.snapshots_per_sensor < 1:
        parser.error("snapshots-per-sensor must be positive")
    root = Path(__file__).resolve().parents[1]
    record = read(root / "results/autonomy/curve_speed_100_sparse_original_start_summary.json")[
        "manifest"
    ]
    manifest = Path(record["path"])
    assert sha(manifest) == record["sha256"]
    output = args.output_root / ("sensor-boundary-" + uuid.uuid4().hex)
    output.mkdir()
    order = ("legacy", "prepared_context", "prepared_context", "legacy") * 3
    write(
        output / "protocol.json",
        {
            "scope": __doc__,
            "reference": record,
            "order": order,
            "required_component_speedup": 1.10,
            "candidate": "INDEPENDENT_CONTEXT_SHARED_IMMUTABLE_BYTES_V1",
            "plant_snapshots_per_sensor": args.snapshots_per_sensor,
            "acceptance": (
                "Equal complete snapshot and ideal-IMU digest in every arm; "
                "no clock advance is timed."
            ),
        },
    )
    write(output / "source.json", source_snapshot(root, output / "source.zip"))
    results = []
    try:
        corpus = inputs(manifest)
        committed = committed_corpus([row[1] for row in corpus])
        params = load_params("configs/quad_params.yaml")
        options = read(manifest)["protocol"]
        plant = SimulationPlant(
            params=params,
            rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
            initial_rotor_state=RotorState.from_command(corpus[0][2]),
            rotor_positions_body_m=rotor_positions_body_m(params),
            dynamics=PreparedRigidBodyDynamics(params),
            environment=CompliantGround(options["ground"], params.body.mass_kg),
        )
        source = plant.initial_input()
        for mode in order:
            results.append(
                measure(
                    mode, source, committed, np.array([0.2, -0.1, 0.3]), args.snapshots_per_sensor
                )
            )
        assert len({r["input_state_imu_sha256"] for r in results}) == 1
        medians = {
            mode: float(np.median([r["us_per_boundary"] for r in results if r["mode"] == mode]))
            for mode in set(order)
        }
        speedup = medians["legacy"] / medians["prepared_context"]
        write(
            output / "result.json",
            {
                "status": "PASS" if speedup >= 1.10 else "EXACT_NO_SPEEDUP_GATE",
                "scope": __doc__,
                "samples": len(committed),
                "results": results,
                "plant_snapshots_per_sensor": args.snapshots_per_sensor,
                "median_us": medians,
                "speedup": speedup,
            },
        )
    except BaseException:
        write(output / "partial-results.json", results)
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    print(output, flush=True)
    print(medians, speedup, flush=True)


if __name__ == "__main__":
    main()
