"""Compare fixed and demand-based thrust at equal delivered tail impulse."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import traceback
import zipfile

import numpy as np
from scipy.optimize import brentq

from analyze_pitch_reserve import summarize
from analyze_stationary_pitch import audit
from pitch_reserve import ROOT, ReserveController, pitch, read, write


SPEC = ROOT / "configs/pitch_equal_impulse.json"
RUN = ROOT / "runs/pitch_equal_impulse_v1"


def casepath(stem, dt):
    suffix = "_1ms" if dt == .001 else "_0p5ms"
    return stem.with_name(stem.name + suffix)


def calibrate(source, plan, references):
    first = casepath(source, .001)
    plant = pitch.VectorPlant(plan, "C", True)
    start, stop = plan["pitch_study"]["pitch_window_s"]
    dt = .001
    period = plan["task"]["control_dt_s"]
    steps = round(period / dt)
    start_index = round(start / dt)
    initial_speed = np.load(first/"trajectory.npz")["samples"][start_index, 18]
    times = np.arange(start_index, round(stop / dt), steps) * dt
    edges = np.minimum(times - start, stop - times) / plan["reserve"]["transition_s"]
    envelope = pitch.legacy.smooth(edges)
    decay = np.exp(-np.arange(1, steps+1) * dt / plant.taus[4])
    floor = plan["reserve"]["base_N"]
    limit = float(plant.kt[4] * plant.wmax[4]**2)

    def impulse(plateau):
        speed = initial_speed
        trace = np.empty(1 + len(times)*steps)
        trace[0] = initial_speed
        for i, driver in enumerate(np.sqrt((floor+(plateau-floor)*envelope)/plant.kt[4])):
            block = driver + (speed-driver)*decay
            trace[1+i*steps:1+(i+1)*steps] = block
            speed = block[-1]
        return float(np.trapezoid(plant.kt[4]*trace**2, dx=dt))

    target = references["demand_slow"]["tail_impulse_pitch_window_Ns"]
    endpoints = [(floor, "base_slow"), (limit, "high_slow")]
    errors = {key: impulse(value)-references[key]["tail_impulse_pitch_window_Ns"] for value, key in endpoints}
    if max(map(abs, errors.values())) > 1e-7:
        raise ValueError(f"Motor impulse calibration inconsistent with archive: {errors}")
    plateau = brentq(lambda level: impulse(level)-target, floor, limit, xtol=1e-12)
    return dict(plateau_N=plateau, target_Ns=target, forward_model_Ns=impulse(plateau),
                hardware_max_N=limit, endpoint_errors_Ns=errors)


def fly(plan, dt):
    path = casepath(RUN/"fixed_slow", dt)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = ReserveController
        pitch.legacy.flight(plan, path, "C", dt, True)
    write(path/"case_plan.json", plan)
    return path


def main():
    spec = read(SPEC)
    source = ROOT/spec["reference"]
    study = ROOT/spec["reference_study"]
    analysis = ROOT/"runs/pitch_reserve_analysis_v1/results.json"
    old = read(analysis)
    base = read(casepath(source, .001)/"case_plan.json")
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", finished_flights=[])
    write(RUN/"manifest.json", status)
    try:
        hashes = read(study/"input_hashes.json")
        for file, digest in hashes.items():
            if hashlib.sha256((ROOT/file).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Archived source mismatch: {file}")
        if not old["verified"]:
            raise RuntimeError("Reference analysis did not pass verification")
        calibration = calibrate(source, base, old["first"])
        write(RUN/"calibration.json", calibration)
        plan = deepcopy(base)
        plan.update(study_id=spec["study"], budget=spec["budget"], equal_impulse=spec)
        plan["case"].update(name="fixed_slow", law="high")
        # This is the controller's chosen plateau. Plant motor limits come from
        # the original vehicle data and are identical to the demand reference.
        plan["reserve"]["cap_N"] = calibration["plateau_N"]
        pitch.archive(RUN, plan)
        snapshots = read(RUN/"input_hashes.json")
        with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
            for p in [SPEC, ROOT/"configs/pitch_reserve.json", analysis]:
                name = p.relative_to(ROOT).as_posix()
                z.write(p, name)
                snapshots[name] = hashlib.sha256(p.read_bytes()).hexdigest()
        write(RUN/"input_hashes.json", snapshots)
        results = {}
        with ProcessPoolExecutor(max_workers=2) as pool:
            jobs = {pool.submit(fly, plan, dt): dt for dt in spec["integration_steps_s"]}
            for job in as_completed(jobs):
                path, dt = job.result(), jobs[job]
                status["finished_flights"].append(path.name)
                write(RUN/"manifest.json", status)
                metrics, _ = summarize(path)
                ref_path = casepath(source, dt)
                reference, _ = summarize(ref_path)
                full = np.load(path/"trajectory.npz")["samples"]
                ref = np.load(ref_path/"trajectory.npz")["samples"]
                idx = round(plan["pitch_study"]["pitch_window_s"][0]/dt)
                entry = float(np.max(abs(full[idx]-ref[idx])))
                delta = metrics["tail_impulse_pitch_window_Ns"]-reference["tail_impulse_pitch_window_Ns"]
                checks = audit(path)
                pair_ok = (entry < 1e-10 and abs(delta) <= spec["impulse_match_absolute_Ns"]
                           and metrics["schedule_error_N"] < 1e-10 and checks["passed"])
                results[path.name] = dict(fixed=metrics, demand=reference, matched_initial_state_max_abs=entry,
                    delta_impulse_Ns=delta, comparison_valid=pair_ok, audit=checks)
                write(RUN/"comparison.json", results)
                print(path.name, metrics["passed"], metrics["position_error_m"], metrics["energy_J"], delta, flush=True)
        refinement = pitch.compare_steps(plan, casepath(RUN/"fixed_slow", .001), casepath(RUN/"fixed_slow", .0005))
        write(RUN/"refinement.json", refinement)
        status["verified"] = (all(r["comparison_valid"] for r in results.values()) and refinement["passed"]
                              and len({r["fixed"]["passed"] for r in results.values()}) == 1)
        if not status["verified"]:
            raise RuntimeError("Matched-impulse comparison requires review")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
