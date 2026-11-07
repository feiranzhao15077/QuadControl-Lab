"""Record synthetic component tests and a fixed offline observed-snapshot screen."""

import argparse
import copy
import hashlib
import json
import pickle
import time
import traceback
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from controllers.reference import PositionReference
from navigation.async_curve_worker import restore_map
from navigation.curve_certificate import CurveSegment, brake_family
from navigation.observed_map import ObservedMap
from navigation.through_curve import certify_through_and_tail, make_through_curve
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_through_curve import verify
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_curve_component_v1.json"


def fixture(spec, free_x=None):
    return SimpleNamespace(
        radius=spec["fixture_envelope_radius_m"], low=np.array(spec["fixture_world_min_enu_m"]),
        high=np.array(spec["fixture_world_max_enu_m"]), revision=7, evidence_views=[],
        spheres=[], certified_capsules=[],
        _covered=lambda low, high: (np.ones(len(low), bool) if free_x is None
                                    else high[:, 0] <= free_x),
    )


def certify(space, curve, spec, *, expired=False):
    s = spec["settings"]
    return certify_through_and_tail(
        space, curve, stop_s=s["stop_duration_s"], limits=s["limits"],
        depth=s["spatial_depth"], split_depth=s["split_depth"],
        tracking_budget=s["tracking_budget_m"], stop_distance=s["stop_distance_m"],
        deadline=time.perf_counter() + (-1. if expired else spec["component_timeout_s"]),
    )


def synthetic(spec, output):
    reference = PositionReference(np.array([0., 0., 2.5]), 0.,
                                  np.array([0.4, 0., 0.]), np.zeros(3))
    turn = make_through_curve(reference, 10., [1.5, 1., 2.5], 5., [0.25, 0.25, 0.])
    linear = CurveSegment(0., 5., np.column_stack((np.linspace(0., 1., 6),
                                                 np.zeros(6), np.full(6, 2.5))))
    free_x = float(brake_family(linear, 3.25)[:, :, 0].max()) + 1.2 + 1e-5
    cases = [(fixture(spec), turn, False), (fixture(spec, free_x), linear, False),
             (fixture(spec), turn, True)]
    outcomes = []
    for name, (space, curve, expired) in zip(spec["cases"], cases, strict=True):
        result = certify(space, curve, spec, expired=expired)
        write(output / (name + ".certificate.json"), result)
        if name == "moving_turn_known_free":
            checked = verify(space, result, spec["settings"])
        elif name == "main_fits_but_tail_restop_unknown":
            assert result["proofs"]["main"]["accepted"]
            assert not result["accepted"] and result["reason"] == "TAIL_UNKNOWN_VOLUME"
            checked = {"status": "PASS", "correct_rejection": result["reason"]}
        else:
            assert not result["accepted"] and result["reason"] == "TIME_BUDGET"
            assert not result["proofs"]
            checked = {"status": "PASS", "correct_rejection": result["reason"]}
        write(output / (name + ".audit.json"), checked)
        outcomes.append({"id": name, "status": "PASS", "accepted": result["accepted"],
                         "reason": result["reason"], "wall_s": result["wall_s"]})
    return outcomes


def observed_screen(spec, output):
    """Fixed candidates, no search/tuning; failures are screen results, not flight passes."""
    screen = spec["observed_screen"]
    folder = Path(screen["flight_directory"])
    assert sha(folder / "manifest.json") == screen["original_manifest_sha256"]
    outcomes = []
    for index, task in enumerate(screen["requests"]):
        request_path = folder / "async-proposals" / task["file"]
        assert sha(request_path) == task["sha256"]
        request = pickle.loads(request_path.read_bytes())  # locally generated archived record
        assert hashlib.sha256(request["map_bytes"]).hexdigest() == request["snapshot_sha256"]
        assert request["target"] == screen["targets_enu_m"][index]
        assert request["limits"] == spec["settings"]["limits"]
        assert request["stop_s"] == spec["settings"]["stop_duration_s"]
        assert request["tracking_budget_m"] == spec["settings"]["tracking_budget_m"]
        assert request["stop_distance_m"] == spec["settings"]["stop_distance_m"]
        original = request_path.with_name(request["request_id"] + ".result.pkl")
        assert sha(original) == task["original_result_sha256"]
        accepted = pickle.loads(original.read_bytes())
        assert accepted["accepted"] and accepted["snapshot_sha256"] == request["snapshot_sha256"]
        space = restore_map(request["map_bytes"])
        assert all(v.source == "ESTIMATED" for v in space.evidence_views)
        assert all(b.id.startswith("observed:") for b in space.boxes)
        assert space.radius == spec["fixture_envelope_radius_m"]
        old = CurveSegment(**request["previous"])
        next_target = (screen["targets_enu_m"][index + 1] if index + 1 < len(screen["requests"])
                       else request["target"])
        direction = np.array(next_target) - np.array(request["target"])
        if index + 1 == len(screen["requests"]):
            direction = np.array(request["target"]) - old.end_m
        terminal = screen["terminal_speed_mps"] * direction / np.linalg.norm(direction)
        curve = make_through_curve(old.evaluate(request["join_s"]), request["join_s"],
                                   request["target"], accepted["proof"]["duration_s"], terminal)
        # Independently rebuilt base ObservedMap, not the candidate's accelerated queries.
        saved = pickle.loads(request["map_bytes"])
        independent = ObservedMap(saved["protocol"])
        for name, value in saved["fields"].items():
            setattr(independent, name, copy.deepcopy(value))
        before = pickle.dumps({name: getattr(space, name) for name in saved["fields"]}, protocol=5)
        result = certify(space, curve, spec)
        write(output / (str(index + 1) + ".observed.certificate.json"), result)
        after = pickle.dumps({name: getattr(space, name) for name in saved["fields"]}, protocol=5)
        assert before == after, "Component mutated observation map"
        checked = verify(independent, result, spec["settings"]) if result["accepted"] else {
            "status": "REJECTED_NOT_FLIGHT_FAILURE", "reason": result["reason"],
        }
        write(output / (str(index + 1) + ".observed.audit.json"), checked)
        outcomes.append({"request_file": task["file"], "accepted": result["accepted"],
                         "reason": result["reason"], "wall_s": result["wall_s"],
                         "terminal_velocity_mps": terminal.tolist(),
                         "snapshot_sha256": request["snapshot_sha256"],
                         "independent_audit": checked["status"]})
    return outcomes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    spec = read(SPEC)
    output = args.output_root / ("through-component-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    try:
        result = {"status": "PASS_COMPONENT_ONLY", "synthetic": synthetic(spec, output),
                  "observed_screen": observed_screen(spec, output),
                  "flight_executed": False, "runtime_promoted": False}
        source_check(output)
    except BaseException:
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        write(output / "result.json", {"status": "FAIL", "runtime_promoted": False})
        raise
    write(output / "result.json", result)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
