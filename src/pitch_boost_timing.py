"""Translate a recorded boost pulse, keeping the pitch reversal fixed."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import numpy as np

from analyze_stationary_pitch import audit
from pitch_boost_window import ROOT, WindowController, casepath, measure, pitch, read, reversal_data, write

SPEC = ROOT/"configs/pitch_boost_timing.json"
RUN = ROOT/"runs/pitch_boost_timing_v1"


def archive(spec):
    stem = ROOT/spec["center_reference"]
    reference = casepath(stem, .001)
    plan = read(reference/"case_plan.json")
    if plan["window"]["width_s"] != 1 or plan["experiment"]["central_reversal_s"] != spec["reversal_s"]:
        raise ValueError("Unexpected reference maneuver")
    for rel,digest in read(stem.parent/"input_hashes.json").items():
        if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Archived source differs: {rel}")
    pitch.archive(RUN, dict(plan, study_id=spec["study_id"], timing=spec, budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
        name = SPEC.relative_to(ROOT).as_posix()
        z.write(SPEC, name)
        hashes[name] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    for dt in spec["physics_dt_s"]:
        path = casepath(stem, dt)
        for file in ["case_plan.json","controls.json","trajectory.npz","summary.json","diagnostics.json"]:
            item = path/file
            hashes[item.relative_to(ROOT).as_posix()] = hashlib.sha256(item.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)


def recorded_commands(path):
    rows = [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]
    return np.array([(r["time_s"],r["tail_target_N"]) for r in rows]).T


def fly(spec, name, dt):
    ref = casepath(ROOT/spec["center_reference"], dt)
    plan = read(ref/"case_plan.json")
    window = plan["window"]
    on, off = window["on_s"], window["off_s"]
    shift = spec["offsets_s"][name]
    window.update(on_s=on+shift, off_s=off+shift)
    plan.update(study_id=spec["study_id"], timing=spec, offset_s=shift, budget=spec["budget"])
    path = casepath(RUN/name, dt)
    write(RUN/(path.name+"_conditions.json"), plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = WindowController
        pitch.legacy.flight(plan, path, "C", dt, slow=plan["case"]["slow"])
    write(path/"case_plan.json", plan)
    metrics = measure(path)
    reversal_data(path, metrics, spec["reversal_s"])
    # Translate the recorded pulse independently of the controller equations.
    times, amounts = recorded_commands(ref)
    clock, command = recorded_commands(path)
    ramp = window["ramp_s"]
    boost = np.where((times >= on-ramp) & (times <= off+ramp), amounts-window["low_N"], 0.)
    expected = amounts-boost + np.interp(clock-shift, times, boost, left=0., right=0.)
    error = float(np.max(np.abs(command-expected)))
    metrics["schedule_error_N"] = error
    last = round((on + min(0,shift) - ramp)/dt) + 1
    samples = np.load(path/"trajectory.npz")["samples"][:last]
    original = np.load(ref/"trajectory.npz")["samples"][:last]
    prefix_error = float(np.max(abs(samples-original)))
    checks = audit(path)
    write(path/"checks.json", dict(audit=checks, initial_state_series_max_abs=prefix_error,
        translated_command_error_N=error, matched_control_clock=bool(np.array_equal(times,clock))))
    write(path/"diagnostics.json", metrics)
    if not (checks["passed"] and np.array_equal(times,clock) and prefix_error < 1e-10 and error < 1e-10):
        raise ValueError(f"Check failed for {path.name}")
    return path, metrics


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights=[])
    write(RUN/"manifest.json", status)
    rows = []
    try:
        archive(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = {pool.submit(fly,spec,name,dt):(name,dt) for dt in spec["physics_dt_s"] for name in spec["offsets_s"]}
            for job in as_completed(jobs):
                path, m = job.result()
                status["new_flights"].append(path.name)
                write(RUN/"manifest.json", status)
                print(path.name, m["passed"], m["position_error_m"], m["energy_J"], flush=True)
        summaries, refinements = {}, {}
        for dt in spec["physics_dt_s"]:
            ref = casepath(ROOT/spec["center_reference"], dt)
            centered = read(ref/"diagnostics.json")
            limit = read(ref/"case_plan.json")["acceptance"]["max_position_error_m"]
            for name,shift in {"early":spec["offsets_s"]["early"],"center":0.,"late":spec["offsets_s"]["late"]}.items():
                path = ref if name == "center" else casepath(RUN/name, dt)
                m = read(path/"diagnostics.json")
                summaries[path.name] = m
                delta = m["tail_impulse_pitch_window_Ns"]-centered["tail_impulse_pitch_window_Ns"]
                rows.append(dict(case=name, offset_s=shift, dt_s=dt, passed=m["passed"],
                    max_position_cm=100*m["position_error_m"], margin_cm=100*(limit-m["position_error_m"]),
                    attitude_deg=m["attitude_error_deg"], impulse_2_9_Ns=m["tail_impulse_pitch_window_Ns"],
                    delta_impulse_Ns=delta, impulse_4_6_Ns=m["reversal"]["impulse_Ns"],
                    force_rms_4_6_N=m["reversal"]["force_rms_N"], angle_travel_4_6_deg=m["reversal"]["angular_travel_deg"],
                    energy_J=m["energy_J"], peak_power_W=m["peak_power_W"], first_failure_s=m["first_position_failure_s"],
                    peak_error_time_s=m["peak_error_time_s"], failed_gates=",".join(m["failed_gates"])))
        for name in spec["offsets_s"]:
            full, half = [casepath(RUN/name,dt) for dt in spec["physics_dt_s"]]
            diff = pitch.compare_steps(read(full/"case_plan.json"),full,half)
            diff["same_gates"] = summaries[full.name]["failed_gates"] == summaries[half.name]["failed_gates"]
            refinements[name] = diff
        with (RUN/"comparison.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        write(RUN/"refinement.json", refinements)
        status["matched_pitch_window_impulse"] = all(abs(r["delta_impulse_Ns"]) <= spec["impulse_match_absolute_Ns"] for r in rows)
        if not all(d["passed"] and d["same_gates"] for d in refinements.values()):
            raise ValueError("Step refinement requires review")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
