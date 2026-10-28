"""New frozen forests for independent emergency-landing validation."""

import argparse
import copy
import hashlib
import json
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT, run_scenario
from navigation.forest import canonical
from navigation.recovery_landing import RecoveryLandingMission
from navigation.recovery_landing import configuration as landing_configuration

SPEC = ROOT / "configs/autonomy/recovery_holdout_v1.json"


def build_scene(scene_id, seed, start, goal):
    """Generate a new irregular forest with an explicitly open route strip.

    This recipe uses geometry only before the frozen trials. The strip is a
    scenario construction constraint, never a route/certificate given to flight.
    """
    rng = np.random.Generator(np.random.PCG64(seed))
    a, b = np.array(start[:2]), np.array(goal[:2])
    forward = (b - a) / np.linalg.norm(b - a)
    side = np.array([-forward[1], forward[0]])
    centers, trees, obstacles = [], [], []
    for index in range(17):
        for _ in range(10000):
            along = rng.uniform(-5.5, 5.5)
            across = rng.uniform(2.15, 4.7) * (-1 if index % 2 else 1)
            center = (a + b) / 2 + forward * along + side * across
            if np.max(np.abs(center)) < 8.1 and all(
                np.linalg.norm(center - old) >= 0.9 for old in centers
            ):
                break
        else:
            raise ValueError("Forest generation budget exhausted")
        center = np.round(center, 5)
        centers.append(center)
        identity = f"{scene_id}-tree-{index + 1:02d}"
        height, radius = rng.uniform(4.0, 4.8), rng.uniform(0.16, 0.24)
        components = []
        layers = [(radius, radius, 0, height, "TRUNK", [0.3, 0.205, 0.12])]
        for layer in range(3):
            width = rng.uniform(0.75, 1.0) * (1 - 0.2 * layer)
            layers.append(
                (
                    width,
                    width * rng.uniform(0.85, 1.1),
                    height - 0.25 + 0.45 * layer,
                    height + 0.35 + 0.4 * layer,
                    "CANOPY",
                    [0.25, 0.43, 0.22],
                )
            )
        for layer, (rx, ry, low, high, role, color) in enumerate(layers):
            component = identity + (".trunk" if layer == 0 else f".canopy-{layer - 1}")
            components.append(component)
            obstacles.append(
                {
                    "id": component,
                    "min_enu_m": [
                        round(center[0] - rx, 5),
                        round(center[1] - ry, 5),
                        round(low, 5),
                    ],
                    "max_enu_m": [
                        round(center[0] + rx, 5),
                        round(center[1] + ry, 5),
                        round(high, 5),
                    ],
                    "role": role,
                    "color_rgb": color,
                }
            )
        trees.append(
            {
                "id": identity,
                "center_xy_m": center.tolist(),
                "cluster": "IRREGULAR",
                "component_ids": components,
            }
        )
    geometry = [{k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in obstacles]
    return {
        "id": scene_id,
        "protocol_id": scene_id,
        "level": 2,
        "seed": seed,
        "style": "SOLID_BLOCK_CANOPY",
        "start_m": start,
        "goal_m": goal,
        "world_min_enu_m": [-10.0, -10.0, 0.0],
        "world_max_enu_m": [10.0, 10.0, 6.0],
        "clearing_radius_m": 1.5,
        "trees": trees,
        "obstacles": obstacles,
        "geometry_sha256": hashlib.sha256(canonical(geometry).encode()).hexdigest(),
    }


def configuration(case_id):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Independent landing dependency changed: {name}")
    task = next((row for row in spec["tasks"] if row["id"] == case_id), None)
    if task is None:
        raise ValueError("Unknown frozen independent landing case")
    forest = copy.deepcopy(next(s for s in spec["scenes"] if s["id"] == task["scene_id"]))
    geometry = [
        {k: row[k] for k in ("id", "min_enu_m", "max_enu_m")} for row in forest["obstacles"]
    ]
    if hashlib.sha256(canonical(geometry).encode()).hexdigest() != forest["geometry_sha256"]:
        raise ValueError("Independent forest geometry changed")
    _, _, protocol, _, _ = landing_configuration("landing_seed1")
    case = {k: copy.deepcopy(forest[k]) for k in ("id", "start_m", "goal_m", "obstacles")}
    protocol.update(
        protocol_id=spec["protocol_id"],
        forest_spec_sha256=hashlib.sha256(canonical(forest).encode()).hexdigest(),
        reachable=[case],
        recovery_landing_task=copy.deepcopy(task),
        independent_landing_protocol_sha256=hashlib.sha256(SPEC.read_bytes()).hexdigest(),
    )
    # Only scene, transport injection time and noise realization vary. Numerical
    # estimator/controller/safety settings remain inherited from the prior version.
    protocol["position_transport"]["start_s"] = task["primary_dropout_start_s"]
    protocol["measurement_noise"]["seed"] = task["noise_seed"]
    protocol["position_recovery"]["backup_seed"] = task["backup_seed"]
    protocol["guarded_forest"]["geometry_sha256"] = forest["geometry_sha256"]
    protocol["independent_landing_scene_id"] = forest["id"]
    return spec, task, protocol, case, forest


def preflight(case_id):
    """Reject declared off-lattice missions before takeoff, without rounding them."""
    _, _, protocol, case, _ = configuration(case_id)
    low = np.array(protocol["world_min_enu_m"])
    grid = protocol["planner"]["grid_m"]
    errors = []
    for key in ("start_m", "goal_m"):
        point = np.array(case[key])
        on_grid = low + np.round((point - low) / grid) * grid
        if not np.allclose(point, on_grid, rtol=0, atol=1e-10):
            errors.append(f"{key}: OFF_PLANNING_LATTICE (grid={grid}m)")
    return errors


def run_case(case_id, output_root):
    errors = preflight(case_id)
    if errors:
        raise ValueError("Independent scene preflight rejected: " + "; ".join(errors))
    spec, task, protocol, case, forest = configuration(case_id)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RecoveryLandingMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("holdout-case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    result_path = folder / "result.json"
    result_path.write_text(json.dumps({"case_id": case_id, "status": "RUNNING"}, indent=2))
    try:
        run_scenario(
            case_id,
            estimated=True,
            mission=mission,
            output_root=folder / "flight",
            measurement_noise=protocol["measurement_noise"],
        )
    except Exception as error:
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        error_text = repr(error)
    else:
        error_text = None
    paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Expected exactly one independent landing manifest")
    manifest = json.loads(paths[0].read_text(encoding="utf-8"))
    result = {
        "case_id": case_id,
        "expectation": task["expectation"],
        "status": manifest["status"],
        "reason": manifest["reason"],
        "exception": error_text,
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "scope": spec["scope"],
    }
    result_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({"result": str(result_path), **result}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run_case(args.case, args.output_root)


if __name__ == "__main__":
    main()
