"""Paired test of one rate-scaled preview horizon for two physical servos."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import ROOT, SequenceController, casepath, measure, pitch, pitch_ticks, read, write, write_table
from pitch_servo_mismatch import RATES, at_speed, verify

SPEC = ROOT/"configs/pitch_rate_scaled_preview.json"
RUN = ROOT/"runs/pitch_rate_scaled_preview_v1"


def prepare(spec):
    nominal = casepath(ROOT/spec["baselines"]["nominal"], .001)
    slow = casepath(ROOT/spec["baselines"]["slow10"], .001)
    template = read(nominal/"case_plan.json")
    servo = read(nominal/"vehicle.json")["servo"]
    assumed = read(slow/"controller_plan.json")
    if (assumed != at_speed(template,servo,1.) or spec["original_horizon_s"] != template["preview"]["matched_horizon_s"]
            or template["sequence"]["reversals_s"] != [[4,5.25],[5.75,7]]):
        raise ValueError("Historical controller or maneuver differs")
    for name,digest in read(slow.parent/"input_hashes.json").items():
        if name.endswith(".py") and hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Historical implementation changed: {name}")
    h = spec["original_horizon_s"]/spec["rate_fraction"]
    assumed["preview"]["matched_horizon_s"] = h
    pitch.archive(RUN,dict(assumed,study_id=spec["study_id"],date=spec["date"],experiment=spec))
    hashes = read(RUN/"input_hashes.json")
    inputs = [SPEC,slow/"controller_plan.json"]
    for name,stem in spec["baselines"].items():
        folder = (ROOT/stem).parent
        if read(folder/"manifest.json")["status"] != "completed":
            raise ValueError(f"Incomplete archived batch: {folder}")
        for dt in spec["steps_s"]:
            path = casepath(ROOT/stem,dt)
            actual = read(path/"vehicle.json")["servo"]
            scale = 1. if name=="nominal" else spec["rate_fraction"]
            if actual != (servo | {k:servo[k]*scale for k in RATES}):
                raise ValueError("Archived rate settings differ")
            inputs.extend(path/f for f in ("case_plan.json","vehicle.json","summary.json","trajectory.npz","controls.json"))
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as bundle:
        bundle.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    for path in inputs:
        hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json",hashes)
    return assumed


def flight(assumed,spec,name,dt):
    old = casepath(ROOT/spec["baselines"][name],dt)
    physical = deepcopy(read(old/"case_plan.json"))
    physical["servo"] = read(old/"vehicle.json")["servo"]
    physical["case"]["slow"] = False
    physical["preview"]["matched_horizon_s"] = assumed["preview"]["matched_horizon_s"]
    physical.update(study_id=spec["study_id"],date=spec["date"],experiment=spec,budget=spec["budget"])
    path = casepath(RUN/name,dt)
    model = pitch.VectorPlant(assumed,"C",False)
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=assumed))
    def build_controller(plant):
        if plant is model or plant.servo is model.servo:
            raise ValueError("Shared servo model")
        return SequenceController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = build_controller
        result = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",assumed)
    write(path/"controller_servo.json",model.servo)
    return path.name,result["task_passed"],result["max_position_error_m"]


def check_pair(path,old,plan,dt):
    ticks = pitch_ticks(path)
    prior = pitch_ticks(old)[:len(ticks)]
    t = np.array([r["time_s"] for r in ticks])
    if not np.array_equal(t,[r["time_s"] for r in prior]):
        raise ValueError("Different control clocks")
    h = plan["preview"]["matched_horizon_s"]
    turns = plan["sequence"]["reversals_s"]
    gravity = pitch.VectorPlant(plan,"C",False)
    force = np.zeros_like(t)
    lead = np.zeros_like(t)
    for (start,end), first_deg in zip(turns,(10.,-10.)):
        cap = (end-start)*plan["preview"]["horizon_cap_fraction_of_reversal"]
        active = (t>=start-cap)&(t<end)
        lead[active] = min(h,cap)
        def trim(times):
            u = np.clip((times-start)/(end-start),0,1)
            angle = first_deg*(1.-2.*u**3*(10.-15.*u+6.*u**2))
            return -gravity.mass*gravity.g*np.sin(np.deg2rad(angle))
        force[active] = trim(t[active]+lead[active])-trim(t[active])
    def error(values):
        return float(np.max(np.abs(values)))
    with np.load(path/"trajectory.npz") as new, np.load(old/"trajectory.npz") as base:
        a,b = new["samples"],base["samples"]
        count = int(np.searchsorted(a[:,0],turns[0][0]-h,side="right"))
        prefix = error(a[:count]-b[:count])
    checks = dict(prefix=prefix,horizon_s=error(lead-[r["tail_angle_preview_s"] for r in ticks]),
                  force_N=error(force-[r["direction_request_x_N"]-r["requested_tail_x_N"] for r in ticks]),
                  thrust_schedule_N=error([r["tail_target_N"]-s["tail_target_N"] for r,s in zip(ticks,prior)]))
    write(path/"pair_checks.json",checks)
    if max(checks.values())>1e-9:
        raise ValueError(f"Paired conditions or control correction differs: {path.name}")


def outcome(path,name,variant):
    row = measure(path,name)
    plan = read(path/"case_plan.json")
    end = plan["sequence"]["reversals_s"][-1][-1]
    with np.load(path/"trajectory.npz") as f:
        s = f["samples"]
    i = round(end/row["dt_s"])
    origin = [0.,0.,plan["task"]["altitude_m"]]
    pos = np.linalg.norm(s[:,1:4]-origin,axis=1)
    row.update(horizon=variant,horizon_ms=plan["preview"]["matched_horizon_s"]*1000,
               end_turn2_position_m=None,end_turn2_vx_mps=None,end_turn2_speed_mps=None,
               post_turn2_peak_m=None,post_turn2_peak_time_s=None)
    if i<len(s):
        j = i+int(np.argmax(pos[i:]))
        row.update(end_turn2_position_m=float(pos[i]),end_turn2_vx_mps=float(s[i,4]),
                   end_turn2_speed_mps=float(np.linalg.norm(s[i,4:7])),post_turn2_peak_m=float(pos[j]),
                   post_turn2_peak_time_s=float(s[j,0]))
    return row


def plot(rows,plan):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    fig,axes = plt.subplots(2,1,figsize=(8.4,5.8),sharex=True,sharey=True,layout="constrained")
    for ax,name,title in zip(axes,("nominal","slow10"),("原速度舵机","实际舵机速度参数降低 10%")):
        for row in rows:
            if row["configuration"]!=name or row["dt_s"]!=.001:
                continue
            with np.load(ROOT/row["source"]/"trajectory.npz") as f:
                s = f["samples"]
            pos = 100*np.linalg.norm(s[:,1:4]-[0.,0.,plan["task"]["altitude_m"]],axis=1)
            candidate = row["horizon"]=="candidate"
            ax.plot(s[:,0],pos,c="#006DA8" if candidate else "#AE4815",ls="-" if candidate else "--",
                    label=f'提前 {row["horizon_ms"]:.2f} ms',lw=1.8)
        for start,end in plan["sequence"]["reversals_s"]:
            ax.axvspan(start,end,color="#788E98",alpha=.14,zorder=-1)
        ax.axhline(plan["acceptance"]["max_position_error_m"]*100,c="#555",ls=":",label="20 cm 上限")
        ax.set(title=title,ylabel="距原位（cm）",xlim=(0,12),ylim=(0,None))
        ax.grid(axis="y",alpha=.18)
        ax.spines[["top","right"]].set_visible(False)
    axes[0].legend(frameon=False,ncol=3,fontsize=8)
    axes[-1].set_xlabel("仿真时间（s），阴影为两次换向")
    for ext in ("png","pdf"):
        fig.savefig(ROOT/f"figures/pitch_rate_scaled_preview.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",new_flights={},reused=[])
    write(RUN/"manifest.json",status)
    try:
        assumed = prepare(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(flight,assumed,spec,n,dt) for dt in spec["steps_s"] for n in spec["baselines"]]
            for job in as_completed(jobs):
                name,passed,peak = job.result()
                status["new_flights"][name] = dict(passed=passed,peak_m=peak)
                write(RUN/"manifest.json",status)
                print(name,passed,round(100*peak,3),flush=True)
        rows,refined = [],{}
        for name,stem in spec["baselines"].items():
            paths = [casepath(RUN/name,dt) for dt in spec["steps_s"]]
            for dt,path in zip(spec["steps_s"],paths):
                old = casepath(ROOT/stem,dt)
                check_pair(path,old,assumed,dt)
                verify(path,casepath(RUN/"nominal",dt),read(old/"vehicle.json")["servo"],assumed["servo"])
                rows.extend([outcome(old,name,"original"),outcome(path,name,"candidate")])
                status["reused"].append(old.relative_to(ROOT).as_posix())
            diff = pitch.compare_steps(assumed,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
            refined[name] = diff
        write_table(RUN/"comparison.csv",rows)
        write(RUN/"refinement.json",refined)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step consistency needs review")
        plot(rows,assumed)
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
