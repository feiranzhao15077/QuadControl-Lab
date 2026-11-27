"""Test both frozen horizons on a previously unused physical servo speed."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import ROOT, SequenceController, casepath, pitch, read, segments, write, write_table
from pitch_rate_scaled_preview import check_pair, outcome
from pitch_servo_mismatch import RATES, at_speed, verify

SPEC = ROOT/"configs/pitch_heldout_slow15.json"
RUN = ROOT/"runs/pitch_heldout_slow15_v1"


def prepare(spec):
    plans = {}
    inputs = [SPEC]
    for name, stem in spec["sources"].items():
        parent = (ROOT/stem).parent
        if read(parent/"manifest.json")["status"] != "completed":
            raise ValueError(f"Incomplete historical source: {parent.name}")
        for rel,digest in read(parent/"input_hashes.json").items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Frozen implementation changed: {rel}")
        coarse,fine = [casepath(ROOT/stem,dt) for dt in spec["steps_s"]]
        ctrl = read(coarse/"controller_plan.json")
        if ctrl != read(fine/"controller_plan.json") or [ctrl["servo"][k] for k in RATES] != [60,100]:
            raise ValueError("Controller plan mismatch")
        plans[name] = ctrl
        for ref in (coarse,fine):
            inputs.extend(ref/f for f in ("controls.json","trajectory.npz","case_plan.json","controller_plan.json","summary.json"))
    # Removing the one experimental variable must leave identical controllers.
    test = deepcopy(plans["candidate"])
    test["preview"]["matched_horizon_s"] = plans["original"]["preview"]["matched_horizon_s"]
    if test != plans["original"]:
        raise ValueError("More than the preview horizon differs between the two controllers")
    pitch.archive(RUN, dict(test,study_id=spec["study_id"],date=spec["date"],experiment=spec))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    for f in inputs:
        hashes[f.relative_to(ROOT).as_posix()] = hashlib.sha256(f.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json",hashes)
    return plans


def fly(ctrl,spec,name,dt):
    reference = casepath(ROOT/spec["sources"][name],dt)
    physical = at_speed(ctrl,ctrl["servo"],spec["physical_rate_fraction"])
    physical.update(study_id=spec["study_id"],date=spec["date"],experiment=spec,budget=spec["budget"])
    model = pitch.VectorPlant(ctrl,"C",False)
    path = casepath(RUN/name,dt)
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=ctrl))
    def build_controller(plant):
        if model is plant or model.servo is plant.servo:
            raise ValueError("Physical and controller models must be independent")
        return SequenceController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = build_controller
        result = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",ctrl)
    write(path/"controller_servo.json",model.servo)
    verify(path,reference,physical["servo"],ctrl["servo"])
    return path.name,result["task_passed"],result["max_position_error_m"]


def plot(rows,plan):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,(pos,velocity) = plt.subplots(2,1,figsize=(8.3,5.6),sharex=True,layout="constrained")
    for row in rows:
        if row["configuration"]!="slow15" or row["dt_s"]!=.001:
            continue
        with np.load(ROOT/row["source"]/"trajectory.npz") as f:
            states = f["samples"]
        distance = 100*np.linalg.norm(states[:,1:4]-[0.,0.,plan["task"]["altitude_m"]],axis=1)
        original = row["horizon"]=="original"
        for ax,y in ((pos,distance),(velocity,states[:,4])):
            ax.plot(states[:,0],y,color="#AD491B" if original else "#0072B2",ls="--" if original else "-",
                    lw=1.8,label=f'提前 {row["horizon_ms"]:.2f} ms')
    pos.axhline(100*plan["acceptance"]["max_position_error_m"],c="#555",ls=":",label="20 cm 上限")
    pos.set(ylabel="距原位（cm）",ylim=(0,None))
    pos.legend(ncol=3,frameon=False,fontsize=8)
    velocity.axhline(0,c="#666",lw=.8)
    velocity.set(ylabel="前后速度（m/s）",xlabel="仿真时间（s），阴影为两次换向")
    for ax in (pos,velocity):
        for a,b in plan["sequence"]["reversals_s"]:
            ax.axvspan(a,b,color="#8A9AA3",alpha=.16,zorder=-1)
        ax.set_xlim(0,plan["task"]["end_s"])
        ax.grid(axis="y",alpha=.2)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("实际舵机速度参数降低 15% 时的连续俯仰换向（1 ms 仿真）")
    for ext in ("png","pdf"):
        fig.savefig(ROOT/f"figures/pitch_heldout_slow15.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",new_flights={},reused=[])
    write(RUN/"manifest.json",status)
    try:
        plans = prepare(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,plan,spec,name,dt) for dt in spec["steps_s"] for name,plan in plans.items()]
            for job in as_completed(jobs):
                case,passed,peak = job.result()
                status["new_flights"][case] = dict(task_passed=passed,max_displacement_m=peak)
                write(RUN/"manifest.json",status)
                print(case,passed,round(100*peak,3),flush=True)
        rows,phases,refined = [],[],{}
        for name,plan in plans.items():
            paths = [casepath(RUN/name,dt) for dt in spec["steps_s"]]
            for path,dt in zip(paths,spec["steps_s"]):
                ref = casepath(ROOT/spec["sources"][name],dt)
                rows.extend((outcome(ref,"slow10",name),outcome(path,"slow15",name)))
                status["reused"].append(ref.relative_to(ROOT).as_posix())
                phases.extend(segments(path,plan,enumerate(plan["sequence"]["reversals_s"],1),name,"continuous"))
                if name=="candidate":
                    check_pair(path,casepath(RUN/"original",dt),plan,dt)
            diff = pitch.compare_steps(plan,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
            refined[name] = diff
        write_table(RUN/"comparison.csv",rows)
        write_table(RUN/"phases.csv",phases)
        write(RUN/"refinement.json",refined)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step refinement requires review")
        plot(rows,plans["candidate"])
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
