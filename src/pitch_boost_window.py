"""Measure the cost of shortening the 4 N plateau around a fixed reversal."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import traceback
import zipfile

import numpy as np

from analyze_stationary_pitch import audit
from pitch_4n_reversal import reversal_data
from pitch_equal_impulse import casepath
from pitch_reserve import ROOT, pitch, read, write
from pitch_reversal_speed import measure

SPEC = ROOT/"configs/pitch_boost_window.json"
RUN = ROOT/"runs/pitch_boost_window_v1"


class WindowController(pitch.PitchController):
    def pitch_tail_thrust(self, t, requested_fx):
        plan = self.p.plan
        rule = plan["window"]
        start, stop = plan["pitch_study"]["pitch_window_s"]
        floor = plan["task"]["tail_bias_N"]
        smooth = pitch.legacy.smooth
        ramp = rule["ramp_s"]
        outer = smooth(min(t-start, stop-t)/ramp)
        boost = smooth(1 + min(t-rule["on_s"], rule["off_s"]-t)/ramp)
        low = rule["low_N"]
        return float(floor + (low-floor)*outer + (rule["high_N"]-low)*boost)


def prepare(spec):
    refs = [casepath(ROOT/spec[k], .001) for k in ["low_reference", "passing_reference"]]
    low, high = [read(p/"case_plan.json") for p in refs]
    if not read(refs[1]/"summary.json")["task_passed"]:
        raise ValueError("Expected a passing baseline")
    for key in ["source","model","module","servo","power","task","controller","acceptance","response_horizon_s","pitch_study"]:
        if low[key] != high[key]:
            raise ValueError(f"Baselines differ in {key}")
    if not all(p["case"]["slow"] and p["case"]["law"] == "high" for p in [low,high]):
        raise ValueError("Expected two fixed-magnitude slow-servo baselines")
    if high["reserve"]["cap_N"] != spec["plateau_N"] or low["reserve"]["transition_s"] != spec["ramp_s"]:
        raise ValueError("Schedule inputs differ from archived conditions")
    for parent in [p.parent for p in refs]:
        for rel, digest in read(parent/"input_hashes.json").items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Archived source changed: {rel}")
    low_level = low.pop("reserve")["cap_N"]
    low.update(study_id=spec["study_id"], date=spec["date"], experiment=spec, budget=spec["budget"])
    low["case"] = dict(low["case"], name="window_slow", law="window")
    low["window"] = dict(low_N=low_level, high_N=spec["plateau_N"], ramp_s=spec["ramp_s"])
    pitch.archive(RUN, low)
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
        for path in [SPEC, *(ref/"case_plan.json" for ref in refs)]:
            name = path.relative_to(ROOT).as_posix()
            z.write(path, name)
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    for attr in ["low_reference", "passing_reference"]:
        for dt in [.001,.0005]:
            ref = casepath(ROOT/spec[attr], dt)
            for file in ["summary.json","trajectory.npz","controls.json"]:
                path = ref/file
                hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return low


def trial(template, width, dt):
    plan = deepcopy(template)
    spec = plan["experiment"]
    center = sum(spec["central_reversal_s"])/2
    rule = plan["window"]
    on, off = center-width/2, center+width/2
    rule.update(on_s=on, off_s=off, width_s=width)
    path = casepath(RUN/f"window_{width:g}s", dt)
    write(RUN/(path.name+"_conditions.json"), plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = WindowController
        pitch.legacy.flight(plan, path, "C", dt, slow=True)
    write(path/"case_plan.json", plan)
    m = measure(path)
    reversal_data(path, m, spec["central_reversal_s"])
    # Verify the delivered schedule commands independently, segment by segment.
    r, base, low, high = rule["ramp_s"], plan["task"]["tail_bias_N"], rule["low_N"], rule["high_N"]
    start, stop = plan["pitch_study"]["pitch_window_s"]
    knots = np.array([start,start+r,on-r,on,off,off+r,stop-r,stop])
    if np.any(np.diff(knots) <= 0):
        raise ValueError("Boost overlaps the outer transitions")
    values = np.array([base,low,low,high,high,low,low,base])
    records = [c for c in read(path/"controls.json") if c["mode"] == "prescribed_pitch"]
    times = np.array([c["time_s"] for c in records])
    j = np.clip(np.searchsorted(knots, times, side="right")-1, 0,len(knots)-2)
    u = (times-knots[j])/(knots[j+1]-knots[j])
    expected = values[j]+(values[j+1]-values[j])*u**3*(10-15*u+6*u**2)
    m["schedule_error_N"] = float(np.max(abs(expected - [c["tail_target_N"] for c in records])))
    # All states match the low-thrust baseline until the start of the boost.
    ref = casepath(ROOT/spec["low_reference"], dt)
    count = round((on-r)/dt)+1
    states = np.load(path/"trajectory.npz")["samples"][:count]
    original = np.load(ref/"trajectory.npz")["samples"][:count]
    delta = float(np.max(abs(states-original)))
    checks = audit(path)
    write(path/"checks.json", dict(audit=checks, matching_prefix_error=delta, schedule_error_N=m["schedule_error_N"]))
    write(path/"diagnostics.json", m)
    if not checks["passed"] or delta > 1e-10 or m["schedule_error_N"] > 1e-10:
        raise ValueError(f"Audit failed for {path.name}")
    return path, m


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights=[])
    write(RUN/"manifest.json", status)
    try:
        plan = prepare(spec)
        screen, confirmed = {}, {}
        with ProcessPoolExecutor(max_workers=3) as pool:
            batch = spec["plateau_widths_s"]
            for dt in [.001, .0005]:
                jobs = {pool.submit(trial,plan,width,dt):width for width in batch}
                ref = casepath(ROOT/spec["passing_reference"], dt)
                baseline_J = read(ref/"summary.json")["electrical_energy_J"]
                for job in as_completed(jobs):
                    width = jobs[job]
                    path, m = job.result()
                    status["new_flights"].append(path.name)
                    write(RUN/"manifest.json", status)
                    m["saving_vs_passed_full_J"] = baseline_J - m["energy_J"] if m["passed"] else None
                    if dt == .001:
                        screen[width] = m
                        write(RUN/"screen.json", screen)
                    else:
                        coarse = ROOT/screen[width]["source"]
                        diff = pitch.compare_steps(plan, coarse, path)
                        same = m["failed_gates"] == screen[width]["failed_gates"]
                        confirmed[width] = dict(metrics=m, difference=diff, same_gates=same)
                        write(RUN/"refinement.json", confirmed)
                        if not diff["passed"] or not same:
                            raise ValueError(f"Step refinement failed for {path.name}")
                    print(path.name, m["passed"], m["position_error_m"], m["energy_J"], flush=True)
                if dt == .001:
                    passed = [w for w in screen if screen[w]["passed"]]
                    best = min(passed, key=lambda w:screen[w]["energy_J"]) if passed else max(batch)
                    shorter_failures = [w for w in screen if w < best and not screen[w]["passed"]]
                    batch = [best] + ([max(shorter_failures)] if passed and shorter_failures else [])
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
