"""Reference-only tail direction preview with a frozen 4 N plateau."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import numpy as np

from analyze_stationary_pitch import audit
from pitch_boost_timing import recorded_commands
from pitch_boost_window import ROOT, casepath, measure, pitch, read, reversal_data, write
from pitch_reserve import ReserveController

SPEC = ROOT/"configs/pitch_angle_preview.json"
RUN = ROOT/"runs/pitch_angle_preview_v1"


class PreviewController(ReserveController):
    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        plant = self.p
        plan = plant.plan
        rule = plan["preview"]
        start, end = rule["central_reversal_s"]
        cap = (end-start)*rule["horizon_cap_fraction_of_reversal"]
        if plan["preview_policy"] == "zero" or t < start-cap or t >= end:
            return requested_fx, 0.
        horizon = 1/plant.servo["angle_gain_per_s"]
        if plan["preview_policy"] == "fixed_matched":
            horizon = rule["matched_horizon_s"]
        if plan["preview_policy"] == "gap":
            limit = np.sin(np.deg2rad(plant.servo["command_limit_deg"]))
            unadvanced = np.arcsin(np.clip(requested_fx/tail,-limit,limit))
            horizon += abs(unadvanced-x[18])/np.deg2rad(plant.servo["rate_command_degps"])
        horizon = min(horizon,cap)
        now = pitch.pitch_reference(max(t,start), plan)
        later = pitch.pitch_reference(np.clip(t+horizon,start,end), plan)
        corrected = requested_fx-plant.mass*plant.g*(np.sin(later)-np.sin(now))
        return float(corrected), float(horizon)


def prepare(spec):
    source = ROOT/spec["baseline"]
    ref = casepath(source,.001)
    plan = read(ref/"case_plan.json")
    if (plan["case"]["law"] != "high" or plan["reserve"]["cap_N"] != 4 or not plan["case"]["slow"]
            or plan["pitch_study"]["pitch_knots_s_deg"][3:5] != [[4,10],[5.5,-10]]):
        raise ValueError("Unexpected reference case")
    for rel,digest in read(source.parent/"input_hashes.json").items():
        if rel.endswith(".py") and rel != "src/stationary_pitch.py":
            if hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Unexpected change to frozen source: {rel}")
    plan.update(study_id=spec["study_id"], preview=spec, budget=spec["budget"])
    pitch.archive(RUN,plan)
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as bundle:
        for f in [SPEC,ref/"case_plan.json"]:
            rel = f.relative_to(ROOT).as_posix()
            bundle.write(f,rel)
            hashes[rel] = hashlib.sha256(f.read_bytes()).hexdigest()
    for dt in [.001,.0005]:
        for filename in ["controls.json","trajectory.npz","summary.json","diagnostics.json"]:
            f = casepath(source,dt)/filename
            hashes[f.relative_to(ROOT).as_posix()] = hashlib.sha256(f.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json",hashes)
    return plan


def verify_direction(plan, path, states, dt):
    logs = [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]
    def column(name):
        return np.array([r[name] for r in logs])
    plant = pitch.VectorPlant(plan,"C",True)
    t = column("time_s")
    raw = column("requested_tail_x_N")
    tail = column("tail_target_N")
    measured = states[np.rint(t/dt).astype(int),19]
    start,end = plan["preview"]["central_reversal_s"]
    cap = (end-start)*plan["preview"]["horizon_cap_fraction_of_reversal"]
    bound = np.sin(np.deg2rad(plant.servo["command_limit_deg"]))
    gap = abs(np.arcsin(np.clip(raw/tail,-bound,bound))-measured)
    mask = (start-cap <= t) & (t < end)
    lead = np.zeros_like(t)
    if plan["preview_policy"] != "zero":
        lead[mask] = 1/plant.servo["angle_gain_per_s"]
    if plan["preview_policy"] == "fixed_matched":
        lead[mask] = plan["preview"]["matched_horizon_s"]
    if plan["preview_policy"] == "gap":
        lead[mask] += gap[mask]/np.deg2rad(plant.servo["rate_command_degps"])
    lead = np.minimum(lead,cap)
    def trim(times):
        u = np.clip((times-start)/(end-start),0,1)
        radians = np.deg2rad(10-20*u**3*(10-15*u+6*u*u))
        return -plant.mass*plant.g*np.sin(radians)
    extra = trim(t+lead)-trim(t)
    expected = raw+extra
    angles = np.arcsin(np.clip(expected/tail,-bound,bound))
    active = (t>=start) & (t<end)
    checks = dict(force_error_N=float(np.max(abs(expected-column("direction_request_x_N")))),
                  angle_error_rad=float(np.max(abs(angles-column("desired_angle_rad")))),
                  horizon_error_s=float(np.max(abs(lead-column("tail_angle_preview_s")))))
    stats = dict(mean_horizon_s=float(np.mean(lead[active])),max_horizon_s=float(lead.max()),
                 time_at_cap_s=float(np.count_nonzero(active & np.isclose(lead,cap))*plan["task"]["control_dt_s"]),
                 max_feedforward_force_N=float(np.max(abs(extra))))
    return checks,stats


def fly(template,policy,dt,output=RUN):
    plan = dict(template,preview_policy=policy)
    spec = plan["preview"]
    ref = casepath(ROOT/spec["baseline"],dt)
    path = casepath(output/policy,dt)
    write(output/(path.name+"_conditions.json"),plan)
    with pitch.installed(), (output/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = PreviewController
        pitch.legacy.flight(plan,path,"C",dt,slow=True)
    write(path/"case_plan.json",plan)
    m = measure(path)
    reversal_data(path,m,spec["central_reversal_s"])
    states = np.load(path/"trajectory.npz")["samples"]
    old = np.load(ref/"trajectory.npz")["samples"]
    start,end = spec["central_reversal_s"]
    before = start-(end-start)*spec["horizon_cap_fraction_of_reversal"]
    count = len(old) if policy == "zero" else round(before/dt)+1
    prefix = float(np.max(abs(states[:count]-old[:count])))
    clock,cmd = recorded_commands(path)
    oldclock,oldcmd = recorded_commands(ref)
    error = float(np.max(abs(cmd-oldcmd[:len(cmd)])))
    checks,stats = verify_direction(plan,path,states,dt)
    checks.update(prefix_max_abs=prefix, magnitude_error_N=error)
    physical = audit(path)
    m["preview"] = stats
    write(path/"checks.json",dict(physics=physical,direction=checks))
    write(path/"diagnostics.json",m)
    if (not physical["passed"] or max(checks.values())>1e-9 or m["schedule_error_N"]>1e-9
            or not np.array_equal(clock,oldclock[:len(clock)])):
        raise ValueError(f"Replay or controller check failed for {path.name}")
    return path,m


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",new_flights=[])
    write(RUN/"manifest.json",status)
    try:
        plan = prepare(spec)
        data = {}
        with ProcessPoolExecutor(max_workers=3) as pool:
            for dt in [.001,.0005]:
                names = [n for n in spec["policies"] if dt == .001 or n != "zero"]
                jobs = {pool.submit(fly,plan,n,dt):n for n in names}
                for job in as_completed(jobs):
                    name = jobs[job]
                    path,m = job.result()
                    data[name,dt] = m
                    status["new_flights"].append(path.name)
                    write(RUN/"manifest.json",status)
                    print(path.name,m["passed"],m["position_error_m"],m["energy_J"],flush=True)
        refined = {}
        for name in ["fixed","gap"]:
            diff = pitch.compare_steps(plan,casepath(RUN/name,.001),casepath(RUN/name,.0005))
            diff["same_gates"] = data[name,.001]["failed_gates"] == data[name,.0005]["failed_gates"]
            refined[name] = diff
        write(RUN/"refinement.json",refined)
        rows = []
        for (name,dt),m in sorted(data.items()):
            rows.append(dict(policy=name,dt_s=dt,passed=m["passed"],max_position_cm=100*m["position_error_m"],
                attitude_deg=m["attitude_error_deg"],force_rms_N=m["reversal"]["force_rms_N"],
                reversal_impulse_Ns=m["reversal"]["impulse_Ns"],angle_travel_deg=m["reversal"]["angular_travel_deg"],
                energy_J=m["energy_J"],peak_W=m["peak_power_W"],peak_error_time_s=m["peak_error_time_s"],
                first_position_failure_s=m["first_position_failure_s"],failed_gates=",".join(m["failed_gates"]),
                **m["preview"]))
        with (RUN/"comparison.csv").open("w",newline="",encoding="utf-8") as f:
            writer = csv.DictWriter(f,fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step refinement requires review")
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__ == "__main__":
    main()
