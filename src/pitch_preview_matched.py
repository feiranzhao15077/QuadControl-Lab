"""Compare a constant tail-direction preview to the previous angle-gap rule."""
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import hashlib
import traceback
import zipfile

import numpy as np

from pitch_angle_preview import ROOT, casepath, fly, pitch, read, write

SPEC = ROOT / "configs/pitch_preview_matched.json"
RUN = ROOT / "runs/pitch_preview_matched_v1"
STEPS = (.001, .0005)


def prepare(spec):
    source = ROOT / spec["reference"]
    first = casepath(source, STEPS[0])
    plan = read(first / "case_plan.json")
    start, end = plan["preview"]["central_reversal_s"]
    ticks = read(first / "controls.json")
    mean = np.mean([r["tail_angle_preview_s"] for r in ticks if start <= r["time_s"] < end])
    if abs(mean - spec["matched_horizon_s"]) > 1e-12:
        raise ValueError("Registered constant differs from the measured mean")
    inputs = [SPEC]
    for dt in STEPS:
        ref = casepath(source, dt)
        if read(ref / "case_plan.json") != plan:
            raise ValueError("Archived step sizes have different conditions")
        inputs.extend(ref / name for name in ("trajectory.npz", "controls.json", "case_plan.json",
                                              "checks.json", "summary.json", "diagnostics.json"))
    # The controller module adds an explicit constant and an output path. All
    # other source dependencies shared with the previous flight remain frozen.
    inherited = read(source.parent / "input_hashes.json")
    for name, digest in inherited.items():
        if name != "src/pitch_angle_preview.py" and hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Archived dependency differs: {name}")
    plan.update(study_id=spec["study_id"], budget=spec["budget"], paired_experiment=spec)
    plan["preview"] = dict(plan["preview"], matched_horizon_s=spec["matched_horizon_s"])
    plan["preview_policy"] = "fixed_matched"
    pitch.archive(RUN, plan)
    hashes = read(RUN / "input_hashes.json")
    with zipfile.ZipFile(RUN / "source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as bundle:
        bundle.write(SPEC, SPEC.relative_to(ROOT).as_posix())
    hashes = inherited | hashes
    for path in inputs:
        hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN / "input_hashes.json", hashes)
    return plan


def compare_pair(plan, dt):
    source = ROOT / plan["paired_experiment"]["reference"]
    paths = [casepath(RUN / "fixed_matched", dt), casepath(source, dt)]
    rows = []
    traces = []
    for path in paths:
        m = read(path / "diagnostics.json")
        rows.append(dict(policy=read(path / "case_plan.json")["preview_policy"], dt_s=dt,
                         source=m["source"], passed=m["passed"], failed_gates=",".join(m["failed_gates"]),
                         mean_horizon_ms=m["preview"]["mean_horizon_s"]*1000,
                         max_position_cm=m["position_error_m"]*100, peak_time_s=m["peak_error_time_s"],
                         force_rms_N=m["reversal"]["force_rms_N"], impulse_Ns=m["reversal"]["impulse_Ns"],
                         attitude_error_deg=m["attitude_error_deg"], peak_W=m["peak_power_W"], energy_J=m["energy_J"]))
        with np.load(path / "trajectory.npz") as data:
            traces.append(data["samples"])
    fixed, gap = traces
    n = min(len(fixed), len(gap))
    time = fixed[:n, 0]
    if not np.array_equal(time, gap[:n, 0]):
        raise ValueError("Nonmatching trajectory times")
    origin = [0., 0., plan["task"]["altitude_m"]]
    f, g = [100*np.linalg.norm(s[:n, 1:4]-origin, axis=1) for s in traces]
    crossings = np.flatnonzero(abs(f-g) > 1.)
    start, end = plan["preview"]["central_reversal_s"]
    points = []
    for t in (start, (start+end)/2, end, end+.5):
        i = round(t/dt)
        if i < n:
            points.append(dict(t_s=t, fixed_cm=float(f[i]), gap_cm=float(g[i])))
    return rows, dict(first_distance_difference_over_1cm_s=float(time[crossings[0]]) if len(crossings) else None,
                      common_end_s=float(time[-1]), samples=points)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights=[], reused=[casepath(ROOT/spec["reference"], dt).name for dt in STEPS])
    write(RUN/"manifest.json", status)
    try:
        plan = prepare(spec)
        with ProcessPoolExecutor(max_workers=2) as pool:
            jobs = [pool.submit(fly, plan, "fixed_matched", dt, RUN) for dt in STEPS]
            for job in as_completed(jobs):
                path, m = job.result()
                status["new_flights"].append(path.name)
                write(RUN/"manifest.json", status)
                print(path.name, m["passed"], m["position_error_m"], flush=True)
        rows, times = [], {}
        for dt in STEPS:
            pair, diagnostic = compare_pair(plan, dt)
            rows.extend(pair)
            times[str(dt)] = diagnostic
        with (RUN/"comparison.csv").open("w", newline="", encoding="utf-8") as f:
            table = csv.DictWriter(f, fieldnames=list(rows[0]))
            table.writeheader()
            table.writerows(rows)
        write(RUN/"timing.json", times)
        dirs = [casepath(RUN/"fixed_matched", dt) for dt in STEPS]
        refined = pitch.compare_steps(plan, *dirs)
        refined["same_gates"] = rows[0]["failed_gates"] == rows[2]["failed_gates"]
        write(RUN/"refinement.json", refined)
        if not (refined["passed"] and refined["same_gates"]):
            raise ValueError("Step-size comparison requires review")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
