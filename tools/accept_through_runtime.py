"""Offline owner-dispatch replay on saved observed maps; no physical-flight claim."""

import argparse
import json
import pickle
import traceback
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from navigation.async_curve_worker import restore_map
from navigation.mission import StopSegment
from navigation.through_curve import make_through_curve
from navigation.through_runtime import (
    ThroughRuntimeCoordinator,
    ThroughRuntimePlan,
    VerifiedThroughLeg,
)
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.accept_through_curve_component import certify
from tools.audit_curve_certificate import power_matrix, restrict_matrix
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_runtime_v1.json"


def new_plan(leg, maximum_path_m):
    events = []
    nav = SimpleNamespace(source="ESTIMATED", event=events.append, pending=None,
                          settings={"settled_error_m": .1})
    clock = [100.]
    plan = ThroughRuntimePlan(nav, leg, maximum_path_m=maximum_path_m, clock=lambda: clock[0])
    nav.plan = plan
    return plan, nav, events, clock


def trace(plan, times):
    rows = []
    for t in times:
        _, ref = plan.at(float(t))
        rows.append(np.concatenate(([t], ref.position_ref_world_m, ref.velocity_ref_world_mps,
                                    ref.acceleration_ref_world_mps2)))
    return np.array(rows)


def independent_trace(leg, times):
    expected = np.empty((len(times), 10))
    expected[:, 0] = times
    for mask, segment in ((times < leg.main.end_s, leg.main),
                          (times >= leg.main.end_s, leg.tail)):
        u = np.clip((times[mask] - segment.start_s) / segment.duration_s, 0., 1.)
        coefficients = power_matrix(5) @ segment.controls
        for order in range(3):
            expected[mask, 1 + order * 3:4 + order * 3] = \
                np.polynomial.polynomial.polyval(u, coefficients).T
            coefficients = (np.arange(1, len(coefficients))[:, None] * coefficients[1:]
                            / segment.duration_s)
    return expected


def fault_dispatch(leg, t, settings, maximum_path_m):
    plan, nav, events, _ = new_plan(leg, maximum_path_m)
    c = ThroughRuntimeCoordinator(nav, settings, leg.main.start_m.copy(), 0.)
    c.state, c.segment, c.cruising, c.event = "NAVIGATE", None, True, events.append
    _, ref = plan.at(t)
    # Explicit logical state fixture, never a physical or measured tracking result.
    fixture = SimpleNamespace(position_world_m=ref.position_ref_world_m,
                              velocity_world_mps=ref.velocity_ref_world_mps)
    c.begin_stop(SimpleNamespace(time_s=t, step_index=round(t * 1000)), fixture,
                 "OFFLINE_REFERENCE_DISPATCH_FAULT_FIXTURE")
    expected = StopSegment.from_reference(t, settings["stop_duration_s"], ref)
    assert np.array_equal(c.segment.points, expected.points)
    assert c.failure["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
    return {"status": "PASS_STOP_DISPATCH_ONLY", "fault_time_s": t,
            "policy": c.failure["policy"], "fault": c.failure, "events": events,
            "physical_tracking_or_hover_verified": False}


def replay(spec, index, output):
    source = Path(spec["component_root"])
    prior = read(source / "protocol.json")
    task = prior["observed_screen"]["requests"][index]
    request_path = (Path(prior["observed_screen"]["flight_directory"])
                    / "async-proposals" / task["file"])
    assert sha(request_path) == task["sha256"]
    request = pickle.loads(request_path.read_bytes())
    space = restore_map(request["map_bytes"])
    path = source / (str(index + 1) + ".observed.certificate.json")
    assert sha(path) == spec["certificate_sha256"][index]
    leg = VerifiedThroughLeg.from_certificate(space, read(path), prior["settings"])
    times = np.unique(np.concatenate((
        np.arange(leg.main.start_s, leg.tail.end_s + .001, .001),
        [leg.main.end_s, leg.tail.end_s, leg.tail.end_s + .01],
    )))
    baseline, _, _, _ = new_plan(leg, spec["maximum_path_m"])
    reference = trace(baseline, times)
    expected = independent_trace(leg, times)
    error = float(np.abs(reference - expected).max())
    assert error < spec["pva_absolute_tolerance"]
    # Unique quintic suffix: same PVA at both ends, so cutover changes ownership
    # without manufacturing flight performance or changing the reference path.
    join = leg.main.start_s + round(leg.main.duration_s * .5 / .01) * .01
    end = leg.main.evaluate(leg.main.end_s)
    curve = make_through_curve(leg.main.evaluate(join), join, leg.main.end_m,
                               leg.main.end_s - join, end.velocity_ref_world_mps,
                               end.acceleration_ref_world_mps2)
    certificate = certify(space, curve, prior)
    write(output / "suffix.certificate.json", certificate)
    replacement = VerifiedThroughLeg.from_certificate(space, certificate, prior["settings"])
    summary = {"status": "PASS_DISPATCH_REPLAY_ONLY", "rows": len(times),
               "independent_pva_max_absolute_error": error, "variants": []}
    for role in spec["variants"]:
        plan, _, events, clock = new_plan(leg, spec["maximum_path_m"])
        if role == "late":
            clock[0] = 100.2
        accepted = plan.arm(leg.main.start_s, replacement,
                            request_started_wall=99.99, service_budget_s=.1)
        if role == "late":
            assert not accepted
        else:
            assert accepted
        if role == "rejected":
            plan.cancel(leg.main.start_s, "INJECTED_ADMISSION_DENIAL")
        if role == "accepted":
            # Include the exact owner-clock join; no late retroactive activation.
            query = np.unique(np.concatenate((times, [join])))
            output_trace = trace(plan, query)
            expected_role = independent_trace(leg, query)
            difference = float(np.abs(output_trace - expected_role).max())
            assert difference < spec["pva_absolute_tolerance"]
            assert plan.leg is replacement
            u = (join - leg.main.start_s) / leg.main.duration_s
            polygon = restrict_matrix(5, 0., u) @ leg.main.controls
            prefix = float(np.linalg.norm(np.diff(polygon, axis=0), axis=1).sum())
            assert abs(plan.total_charge - prefix - replacement.charge) < 1e-10
        else:
            output_trace = trace(plan, times)
            assert np.array_equal(output_trace, reference)
            assert plan.leg is leg
            difference = 0.
        np.save(output / (role + ".reference.npy"), output_trace, allow_pickle=False)
        write(output / (role + ".events.json"), events)
        summary["variants"].append({"role": role, "status": "PASS",
                                    "reference_max_absolute_difference": difference,
                                    "total_charge_m": plan.total_charge})
    faults = [("main", leg.main.start_s + leg.main.duration_s * .5),
              ("boundary", leg.main.end_s), ("tail", leg.main.end_s + 1.),
              ("hold", leg.tail.end_s)]
    for name, t in faults:
        result = fault_dispatch(leg, t, spec["fault_settings"], spec["maximum_path_m"])
        write(output / ("fault-" + name + ".json"), result)
    summary["fault_dispatches"] = [name for name, _ in faults]
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    spec = read(SPEC)
    assert sha(Path(spec["component_root"]) / "protocol.json") == spec["component_protocol_sha256"]
    output = args.output_root / ("through-runtime-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results = []
    try:
        for index in range(len(spec["certificate_sha256"])):
            folder = output / str(index + 1)
            folder.mkdir()
            result = replay(spec, index, folder)
            write(folder / "result.json", result)
            results.append(result)
            print(json.dumps({"snapshot": index + 1, **result}), flush=True)
        source_check(output)
    except BaseException:
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        write(output / "result.json", {"status": "FAIL", "completed": results})
        raise
    write(output / "result.json", {"status": "PASS_DISPATCH_REPLAY_ONLY", "results": results,
                                    "new_physical_flight": False, "runtime_promoted": False})


if __name__ == "__main__":
    main()
