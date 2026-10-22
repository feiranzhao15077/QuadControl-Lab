"""Static sensor/certificate bench at old failure poses; NOT a flight experiment."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from core.state import QuadState
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.observed_map import ObservedMap
from navigation.unknown import ROOT
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnosis", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = json.loads(args.diagnosis.read_text(encoding="utf-8"))["cases"]
    spec = json.loads((ROOT / "configs/autonomy/phase7_certificate_development.json").read_text())
    result = {"scope": "STATIC_SENSOR_BENCH_ZERO_DYNAMICS_NOT_FLIGHT_OR_ACCEPTANCE", "results": []}
    for row in rows:
        if row["reason"] == "NO_CERTIFIED_PROGRESS":
            continue
        m = json.loads(Path(row["physical_manifest"]).read_text())
        p = m["mission_protocol"]
        p["navigation"].update(spec["navigation_overrides"])
        p["sensor"].update(spec["sensor_scan_overrides"])
        case = p["reachable"][0]
        sensor = SupportPlaneFilteredDepth(
            World(case, p), p["sensor"], p["mission"]["support_plane_extension_min_m"]
        )
        mapping = ObservedMap(p)
        state = QuadState.from_vector(np.array(m["final_state"]))
        held = object()
        frames = []

        def observe(
            step,
            committed,
            previous,
            sensor=sensor,
            mapping=mapping,
            state=state,
            source=m["observation_source"],
            frames=frames,
        ):
            packet = sensor.sample(step, committed)
            mapping.update(packet, state, source)
            frames.append(packet.document())

        list(
            SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
                spec=SimulationSpec(
                    dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=1.2
                ),
                initial_state=state.as_vector(),
                initial_plant_input=held,
                hooks=SchedulerHooks(
                    on_sensor_context=observe,
                    on_dynamics=lambda step, vector, held: np.zeros(13),
                    on_plant_input=lambda step, vector, command, held=held: held,
                ),
            )
        )
        if row["reason"].startswith("TAKEOFF"):
            assert mapping.bootstrap(p["navigation"])
        else:
            # Recorded V1 accepted goal segment proves this sphere independently
            # of this synthetic sensing bench. Never inject an unknown free area.
            goal = np.array(case["goal_m"])
            assert any(np.array_equal(plan["target_enu_m"], goal) for plan in row["last_plans"])
            mapping.spheres.append((goal, mapping.radius))
        corridor = next(c for c in row["corridors"] if not c["accepted"])
        began = time.perf_counter()
        accepted, nodes = mapping.certify(corridor["start_enu_m"], corridor["end_enu_m"], 7)
        item = {
            "case_id": row["case_id"],
            "accepted": accepted,
            "nodes": nodes,
            "wall_s": time.perf_counter() - began,
            "sensor_frames": len(frames),
            "scan_orientations": len(mapping.scan_views),
        }
        result["results"].append(item)
        print(json.dumps(item), flush=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)


if __name__ == "__main__":
    main()
