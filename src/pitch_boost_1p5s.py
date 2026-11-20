"""Test an unchanged one-second boost and long plateau on a faster reversal."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import numpy as np

from pitch_boost_timing import recorded_commands
from pitch_boost_window import ROOT, WindowController, casepath, measure, pitch, read, reversal_data, write
from pitch_reserve import ReserveController

SPEC = ROOT/"configs/pitch_boost_1p5s.json"
RUN = ROOT/"runs/pitch_boost_1p5s_v1"


def prepare(spec):
    control = read(ROOT/spec["same_maneuver_reference"]/"case_plan.json")
    plans = {}
    sources = [SPEC, ROOT/spec["same_maneuver_reference"]/"case_plan.json"]
    for name, stem in spec["timing_parents"].items():
        path = casepath(ROOT/stem, .001)
        sources.append(path/"case_plan.json")
        plan = read(path/"case_plan.json")
        start, end = spec["central_reversal_s"]
        knots = plan["pitch_study"]["pitch_knots_s_deg"]
        if knots[3:5] != [[start,10],[6,-10]]:
            raise ValueError("Unexpected archived reference")
        knots[4][0] = end
        for key in ["source","model","module","power","task","acceptance","controller",
                    "servo","response_horizon_s","pitch_study"]:
            if plan[key] != control[key]:
                raise ValueError(f"Different {key} from the archived 1.5 s maneuver")
        if not plan["case"]["slow"]:
            raise ValueError("Expected slow servo")
        if name == "short":
            w = plan["window"]
            mid = (start+end)/2
            if (w["on_s"],w["off_s"],w["ramp_s"],w["high_N"]) != (mid-.5,mid+.5,.4,4):
                raise ValueError("Short pulse is not aligned with the new midpoint")
        elif plan["case"]["law"] != "high" or plan["reserve"]["cap_N"] != 4:
            raise ValueError("Unexpected long plateau")
        for rel,digest in read(path.parent/"input_hashes.json").items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Archived source differs: {rel}")
        plan.update(study_id=spec["study_id"], experiment=spec, budget=spec["budget"])
        plan.pop("timing", None)
        plan.pop("offset_s", None)
        plan["speed_test"] = dict(policy=name, duration_s=end-start)
        plans[name] = plan
    pitch.archive(RUN, plans["short"])
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
        for source in sources:
            rel = source.relative_to(ROOT).as_posix()
            z.write(source, rel)
            hashes[rel] = hashlib.sha256(source.read_bytes()).hexdigest()
    for stem in spec["timing_parents"].values():
        for dt in spec["physics_dt_s"]:
            parent = casepath(ROOT/stem, dt)
            for file in ["controls.json", "trajectory.npz"]:
                source = parent/file
                hashes[source.relative_to(ROOT).as_posix()] = hashlib.sha256(source.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return plans


def fly(plan, name, dt):
    spec = plan["experiment"]
    parent = casepath(ROOT/spec["timing_parents"][name], dt)
    path = casepath(RUN/name, dt)
    write(RUN/(path.name+"_conditions.json"),plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = WindowController if name == "short" else ReserveController
        pitch.legacy.flight(plan, path, "C", dt, slow=True)
    write(path/"case_plan.json",plan)
    metrics = measure(path,parent)
    reversal_data(path, metrics, spec["central_reversal_s"])
    clock, actual = recorded_commands(path)
    times, expected = recorded_commands(parent)
    error = float(np.max(abs(actual-expected[:len(clock)])))
    metrics["schedule_error_N"] = error
    write(path/"diagnostics.json",metrics)
    if not np.array_equal(clock,times[:len(clock)]) or error > 1e-10:
        raise ValueError("Thrust command trace differs from the archived policy")
    return path,metrics


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights=[])
    write(RUN/"manifest.json",status)
    try:
        plans = prepare(spec)
        outcomes = {}
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = {pool.submit(fly,plan,name,dt):(name,dt) for name,plan in plans.items() for dt in spec["physics_dt_s"]}
            for job in as_completed(jobs):
                path, m = job.result()
                outcomes[jobs[job]] = m
                status["new_flights"].append(path.name)
                write(RUN/"manifest.json",status)
                print(path.name, m["passed"], m["position_error_m"], m["failed_gates"], flush=True)
        refs = {}
        rows = []
        for name,plan in plans.items():
            a,b = spec["physics_dt_s"]
            diff = pitch.compare_steps(plan, casepath(RUN/name,a), casepath(RUN/name,b))
            diff["same_gates"] = outcomes[name,a]["failed_gates"] == outcomes[name,b]["failed_gates"]
            refs[name] = diff
            for dt in spec["physics_dt_s"]:
                m = outcomes[name,dt]
                s = read(ROOT/m["source"]/"summary.json")
                rows.append(dict(policy=name, physics_dt_s=dt, passed=m["passed"], duration_s=s["duration_s"],
                    max_position_cm=100*m["position_error_m"],
                    margin_cm=100*(plan["acceptance"]["max_position_error_m"]-m["position_error_m"]),
                    attitude_error_deg=m["attitude_error_deg"], energy_J=m["energy_J"], peak_W=m["peak_power_W"],
                    peak_error_time_s=m["peak_error_time_s"], position_failure_s=m["first_position_failure_s"],
                    reversal_force_error_rms_N=m["reversal"]["force_rms_N"], reversal_impulse_Ns=m["reversal"]["impulse_Ns"],
                    reversal_angle_travel_deg=m["reversal"]["angular_travel_deg"],
                    pitch_window_impulse_Ns=m["tail_impulse_pitch_window_Ns"], failed_gates=",".join(m["failed_gates"])))
        with (RUN/"comparison.csv").open("w",newline="",encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        write(RUN/"refinement.json",refs)
        if not all(v["passed"] and v["same_gates"] for v in refs.values()):
            raise ValueError("Time-step sensitivity requires review")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__ == "__main__":
    main()
