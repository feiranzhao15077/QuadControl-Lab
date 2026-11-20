"""Transfer two frozen direction-preview policies to a shorter pitch reversal."""
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import hashlib
import traceback
import zipfile

import numpy as np

from pitch_angle_preview import ROOT, casepath, fly, pitch, read, write
from plot_pitch_preview_matched import plot_pair

SPEC = ROOT / "configs/pitch_preview_transfer_1p25s.json"
RUN = ROOT / "runs/pitch_preview_transfer_1p25s_v1"


def prepare(spec):
    source = ROOT / spec["source_case"]
    plan = read(source / "case_plan.json")
    start, end = spec["central_reversal_s"]
    knots = plan["pitch_study"]["pitch_knots_s_deg"]
    if knots[3:5] != [[start, 10], [5.5, -10]] or not start < end < knots[5][0]:
        raise ValueError("Unexpected reversal timing")
    for name, digest in read(source.parent / "input_hashes.json").items():
        if name.endswith(".py") and hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Archived dependency changed: {name}")
    plan.update(study_id=spec["study_id"], date=spec["date"], budget=spec["budget"], transfer=spec)
    knots[4][0] = end
    plan["preview"]["central_reversal_s"] = [start, end]
    pitch.archive(RUN, plan)
    hashes = read(RUN / "input_hashes.json")
    with zipfile.ZipFile(RUN / "source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        for path in [SPEC, source/"case_plan.json"]:
            name = path.relative_to(ROOT).as_posix()
            archive.write(path, name)
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    # fly() uses the older zero-preview flight only for the unchanged prefix
    # and thrust-magnitude schedule. Its 1.5 s results are not a 1.25 s control.
    for dt in spec["steps_s"]:
        original = casepath(ROOT/plan["preview"]["baseline"], dt)
        for filename in ["controls.json", "trajectory.npz"]:
            path = original / filename
            hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return plan


def result_row(path, plan, dt, policy):
    m = read(path/"diagnostics.json")
    start, end = plan["preview"]["central_reversal_s"]
    with np.load(path/"trajectory.npz") as trace:
        states = trace["samples"]
    distance_cm = 100*np.linalg.norm(states[:,1:4]-[0., 0., plan["task"]["altitude_m"]], axis=1)
    row = dict(policy=policy, dt_s=dt, duration_s=float(states[-1,0]), passed=m["passed"],
               failed_gates=",".join(m["failed_gates"]), max_position_cm=m["position_error_m"]*100,
               peak_time_s=m["peak_error_time_s"], first_position_crossing_s=m["first_position_failure_s"],
               max_attitude_error_deg=m["attitude_error_deg"], force_rms_N=m["reversal"]["force_rms_N"],
               tail_impulse_Ns=m["reversal"]["impulse_Ns"], energy_J=m["energy_J"], peak_power_W=m["peak_power_W"],
               mean_horizon_ms=m["preview"]["mean_horizon_s"]*1000, max_horizon_ms=m["preview"]["max_horizon_s"]*1000,
               time_at_cap_s=m["preview"]["time_at_cap_s"])
    for name, t in [("start",start), ("midpoint",(start+end)/2), ("end",end), ("after_0p5s",end+.5)]:
        i = round(t/dt)
        row[name+"_position_cm"] = float(distance_cm[i]) if i < len(states) else None
    return row


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", flights={})
    write(RUN/"manifest.json", status)
    try:
        plan = prepare(spec)
        rows = []
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = {pool.submit(fly, plan, policy, dt, RUN):(policy, dt)
                    for dt in spec["steps_s"] for policy in spec["policies"]}
            for job in as_completed(jobs):
                policy, dt = jobs[job]
                path, m = job.result()
                rows.append(result_row(path, plan, dt, policy))
                status["flights"][path.name] = dict(task_passed=m["passed"], failed_gates=m["failed_gates"])
                write(RUN/"manifest.json", status)
                print(path.name, m["passed"], round(100*m["position_error_m"], 3), flush=True)
        with (RUN/"comparison.csv").open("w", newline="", encoding="utf-8") as out:
            table = csv.DictWriter(out, fieldnames=rows[0].keys())
            table.writeheader()
            table.writerows(sorted(rows, key=lambda r:(-r["dt_s"], r["policy"])))
        refinements = {}
        for policy in spec["policies"]:
            dirs = [casepath(RUN/policy, dt) for dt in spec["steps_s"]]
            diff = pitch.compare_steps(plan, *dirs)
            diff["same_gates"] = status["flights"][dirs[0].name] == status["flights"][dirs[1].name]
            refinements[policy] = diff
        write(RUN/"refinement.json", refinements)
        if not all(v["passed"] and v["same_gates"] for v in refinements.values()):
            raise ValueError("Step-size consistency requires review")
        plot_pair(casepath(RUN/"fixed_matched", .001), casepath(RUN/"gap", .001),
                  "1.25 秒原地俯仰换向（1 ms 仿真）", "pitch_preview_transfer_1p25s")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
