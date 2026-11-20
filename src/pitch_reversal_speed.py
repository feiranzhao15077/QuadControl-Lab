"""Change the central pitch reversal time with two frozen tail thrust policies."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import numpy as np

from analyze_pitch_reserve import summarize
from analyze_stationary_pitch import audit
from pitch_equal_impulse import casepath
from pitch_reserve import ROOT, ReserveController, pitch, read, write

SPEC = ROOT/"configs/pitch_reversal_speed.json"
RUN = ROOT/"runs/pitch_reversal_speed_v1"


def case_path(spec, policy, duration, dt):
    if duration == spec["baseline_duration_s"]:
        stem = ROOT/spec["baseline"][policy]
    else:
        stem = RUN/f"{policy}_{round(duration*1000)}ms_reversal"
    return casepath(stem, dt)


def prepare(spec):
    sources = {}
    plans = {}
    for policy, stem in spec["baseline"].items():
        path = casepath(ROOT/stem, .001)
        plan = read(path/"case_plan.json")
        if plan["pitch_study"]["pitch_knots_s_deg"][3:6] != [[4,10],[7,-10],[7.5,-10]]:
            raise ValueError("Unexpected reference knots")
        plans[policy] = plan
        for file in ["case_plan.json", "trajectory.npz", "summary.json"]:
            p = path/file
            sources[p.relative_to(ROOT).as_posix()] = hashlib.sha256(p.read_bytes()).hexdigest()
        frozen = read(path.parent/"input_hashes.json")
        for rel, digest in frozen.items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Frozen code differs: {rel}")
    for key in ["pitch_study","model","module","servo","power","task","controller","acceptance","response_horizon_s"]:
        if plans["fixed"][key] != plans["demand"][key]:
            raise ValueError(f"Unmatched archived condition: {key}")
    pitch.archive(RUN, dict(plans["fixed"], study_id=spec["study_id"], speed_protocol=spec))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
        for p in [SPEC, *(ROOT/k for k in sources if k.endswith("case_plan.json"))]:
            name = p.relative_to(ROOT).as_posix()
            z.write(p, name)
            hashes[name] = hashlib.sha256(p.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    write(RUN/"baseline_inputs.json", sources)


def flight(spec, policy, duration, dt):
    plan = read(case_path(spec, policy, spec["baseline_duration_s"], .001)/"case_plan.json")
    knots = plan["pitch_study"]["pitch_knots_s_deg"]
    knots[4][0] = knots[3][0] + duration
    plan.update(study_id=spec["study_id"], date=spec["date"], budget=spec["boundary"],
                speed_test=dict(policy=policy, duration_s=duration))
    path = case_path(spec, policy, duration, dt)
    write(RUN/(path.name+"_conditions.json"), plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = ReserveController
        pitch.legacy.flight(plan, path, "C", dt, slow=True)
    write(path/"case_plan.json", plan)
    return path


def measure(path, reference=None):
    metrics, (times, pos, thrust, angle) = summarize(path)
    summary = read(path/"summary.json")
    states = np.load(path/"trajectory.npz")["samples"]
    event = metrics["first_position_failure_s"]
    metrics["peak_error_time_s"] = float(times[np.argmax(pos)])
    metrics["peak_hinge_rate_deg_s"] = summary["peak_alpha_rate_degps"]
    metrics["crossing"] = None
    if event is not None:
        i = int(np.searchsorted(times, event))
        controls = read(path/"controls.json")
        ci = int(np.searchsorted([r["time_s"] for r in controls], event, side="right") - 1)
        row = controls[ci]
        fx = float(thrust[i]*np.sin(states[i,19]))
        req = row.get("requested_tail_x_N")
        metrics["crossing"] = dict(time_s=event, angle_deg=float(angle[i]),
            hinge_rate_deg_s=float(np.rad2deg(states[i,20])), tail_speed_rad_s=float(states[i,18]),
            controller_time_s=row["time_s"], requested_x_N=req, delivered_x_N=fx,
            residual_x_N=None if req is None else req-fx)
    if reference is not None:
        end = round(4 / summary["physics_dt_s"]) + 1
        old = np.load(reference/"trajectory.npz")["samples"][:end]
        prefix_error = float(np.max(np.abs(old-states[:end])))
        checks = audit(path)
        write(path/"checks.json", dict(audit=checks, archived_prefix_max_abs=prefix_error))
        if prefix_error > 1e-10 or not checks["passed"] or metrics["schedule_error_N"] > 1e-10:
            raise ValueError(f"Audit failed: {path}")
    return metrics


def task_edges(rows):
    # Walk the actually tested durations, from the slowest reversal to the fastest.
    ordered = sorted(rows, reverse=True)
    return [(a,b) for a,b in zip(ordered, ordered[1:]) if rows[a]["passed"] != rows[b]["passed"]]


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    baseline = spec["baseline_duration_s"]
    first, refined = {p:{} for p in spec["baseline"]}, {}
    status = dict(status="running", new_flights=[])
    write(RUN/"manifest.json", status)
    try:
        prepare(spec)
        for policy in first:
            first[policy][baseline] = measure(case_path(spec, policy, baseline, .001))
        with ProcessPoolExecutor(max_workers=4) as pool:
            def run_cases(jobs, dt):
                pending = {pool.submit(flight, spec, p, duration, dt):(p, duration) for p,duration in jobs}
                for future in as_completed(pending):
                    policy, duration = pending[future]
                    path = future.result()
                    status["new_flights"].append(path.name)
                    write(RUN/"manifest.json", status)
                    metrics = measure(path, case_path(spec, policy, baseline, dt))
                    write(path/"diagnostics.json", metrics)
                    print(path.name, metrics["passed"], metrics["position_error_m"], metrics["failed_gates"], flush=True)
                    if dt == .001:
                        first[policy][duration] = metrics
                        write(RUN/"screen.json", first)
                    else:
                        coarse = case_path(spec, policy, duration, .001)
                        difference = pitch.compare_steps(read(path/"case_plan.json"), coarse, path)
                        agree = set(metrics["failed_gates"]) == set(first[policy][duration]["failed_gates"])
                        refined[path.name] = dict(metrics=metrics, difference=difference, same_gates=agree)
                        write(RUN/"refinement.json", refined)
                        if not difference["passed"] or not agree:
                            raise ValueError(f"Step refinement requires review: {path.name}")

            run_cases([(p,d) for d in spec["screen_duration_s"] for p in first], .001)
            edges = [task_edges(rows) for rows in first.values()]
            if len(edges[0]) == 1 and edges[0] == edges[1]:
                midpoint = sum(edges[0][0])/2
                run_cases([(p,midpoint) for p in first], .001)
            checks = []
            for policy, rows in first.items():
                endpoints = {t for pair in task_edges(rows) for t in pair}
                endpoints.add(min(t for t in rows if rows[t]["passed"]))
                checks.extend((policy,t) for t in sorted(endpoints) if t != baseline)
            run_cases(checks, .0005)
        status.update(status="completed", transitions_s={p:task_edges(rows) for p,rows in first.items()})
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
