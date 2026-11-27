"""Run two frozen amplitudes against a recorded two-knot reference batch."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from pathlib import Path
import traceback
import zipfile

import matplotlib.pyplot as plt

from pitch_two_knot_amplitude_pair import (
    JointController, ROOT, audit, casepath, digest, excursion, measure, pitch, read,
    samples, write, write_table,
)


def reference_path(spec, speed, dt):
    stem = ROOT/spec["reference_run"]/(spec["reference_case_prefix"]+"_"+speed)
    return casepath(stem,dt)


def prepare(spec_path, spec, out):
    parent = ROOT/spec["reference_run"]
    record = read(parent/"manifest.json")
    if record["status"] != "completed" or not record["refinement_consistent"]:
        raise ValueError("Reference batch or step refinement incomplete")
    baselines = record["baselines"]
    inputs = {spec_path,parent/"manifest.json",parent/"refinement.json"}
    for rel,stored in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT/rel)!=stored:
            raise ValueError(f"Historical implementation changed: {rel}")
    ctrl = read(casepath(ROOT/baselines["nominal"],spec["steps_s"][0])/"controller_plan.json")
    knots = spec["expected_knots_s"]
    ref_amp = spec["reference_amplitude_N"]
    expected = dict(ctrl,joint_dwell_turn=dict(knots_s=knots,correction_N=[0.,ref_amp,ref_amp,0.,0.]))
    for speed,stem in baselines.items():
        for dt in spec["steps_s"]:
            ref,zero = reference_path(spec,speed,dt),casepath(ROOT/stem,dt)
            if (read(ref/"controller_plan.json")!=expected or read(zero/"controller_plan.json")!=ctrl
                    or read(ref/"case_plan.json")!=read(zero/"case_plan.json")):
                raise ValueError(f"Reference conditions differ: {ref}")
            for path in (ref,zero):
                inputs.update(path/f for f in ("case_plan.json","controller_plan.json","vehicle.json",
                                               "trajectory.npz","controls.json","summary.json"))
    pitch.archive(out,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,budget=spec["budget"]))
    hashes = read(out/"input_hashes.json")
    with zipfile.ZipFile(out/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as z:
        z.write(spec_path,spec_path.relative_to(ROOT).as_posix())
    hashes.update({p.relative_to(ROOT).as_posix():digest(p) for p in inputs})
    write(out/"input_hashes.json",hashes)
    return baselines,ctrl


def flight(spec,out,ctrl,base_stem,speed,label,amp,dt):
    zero = casepath(ROOT/base_stem,dt)
    ref = reference_path(spec,speed,dt)
    path = casepath(out/f"{label}_{speed}",dt)
    physical = read(ref/"case_plan.json")
    knots,coeff = spec["expected_knots_s"],[amp,amp,0.]
    model_plan = dict(ctrl,joint_dwell_turn=dict(knots_s=knots,correction_N=[0.,*coeff,0.]))
    write(out/(path.name+"_conditions.json"),dict(physical=physical,controller=model_plan))
    model = pitch.VectorPlant(model_plan,"C",False)
    actual_servo = read(ref/"vehicle.json")["servo"]
    def controller(plant):
        if plant.servo is model.servo or plant.servo!=actual_servo:
            raise ValueError("Shared or unmatched physical servo")
        return JointController(model)
    with pitch.installed(), (out/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        r = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",model_plan)
    audit(zero,path,knots,coeff,dt)
    return path.name,dict(speed=speed,amplitude_N=amp,dt_s=dt,passed=r["task_passed"],complete=r["completed"],
                          peak_m=r["max_position_error_m"],abort_reason=r["abort_reason"],
                          failed_gates=[k for k,v in r["checks"].items() if not v])


def summarize(spec,out,ctrl,speeds):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,axes = plt.subplots(len(speeds),1,figsize=(8,5.8),sharex=True,layout="constrained",squeeze=False)
    rows,refinements = [],{}
    for speed,ax in zip(speeds,axes[:,0],strict=True):
        for dt in spec["steps_s"]:
            cases = [(spec["reference_amplitude_N"],reference_path(spec,speed,dt))]
            cases += [(amp,casepath(out/f"{label}_{speed}",dt)) for label,amp in spec["candidate_amplitudes_N"].items()]
            common = min(round(read(p/"summary.json")["duration_s"]/dt)+1 for _,p in cases)
            for (amp,p),color,style in zip(cases,("#555555","#A2471F","#006DA8"),(":","--","-"),strict=True):
                s = samples(p)
                rows.append(measure(p,spec,speed,amp,dt,common)|excursion(s,spec["early_window_s"][1]))
                if dt==spec["steps_s"][0]:
                    ax.plot(s[:,0],s[:,1]*100,color=color,ls=style,label=f"{amp:.2f} N")
        for label in spec["candidate_amplitudes_N"]:
            paths = [casepath(out/f"{label}_{speed}",dt) for dt in spec["steps_s"]]
            diff = pitch.compare_steps(ctrl,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"]==read(paths[1]/"summary.json")["checks"]
            refinements[f"{label}_{speed}"] = diff
        cap = 100*ctrl["acceptance"]["max_position_error_m"]
        for y in (-cap,cap):
            ax.axhline(y,c="#666",ls="-.",lw=.85)
        ax.axvspan(spec["expected_knots_s"][0],spec["expected_knots_s"][-2],color="#8493A0",alpha=.14)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.18)
        ax.set(ylabel="前后位置（cm）",title="名义舵机速度" if speed=="nominal" else "舵机速度降低 15%")
    axes[0,0].legend(frameon=False,ncol=3)
    axes[-1,0].set(xlim=(0,ctrl["task"]["end_s"]),xlabel="仿真时间（s），正值向前，阴影为早期修正时段")
    fig.suptitle("双点早期修正的闭环轨迹（1 ms 仿真，水平虚线为 ±20 cm）")
    fig.savefig(ROOT/"figures"/(out.name+".png"),dpi=165)
    plt.close(fig)
    write_table(out/"comparison.csv",rows)
    write(out/"refinement.json",refinements)
    return all(r["passed"] and r["same_gates"] for r in refinements.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config",type=Path)
    path = parser.parse_args().config.resolve()
    spec = read(path)
    out = ROOT/"runs"/spec["study_id"]
    out.mkdir(exist_ok=False)
    status = dict(status="preparing",reference_run=spec["reference_run"],new_flights={})
    write(out/"manifest.json",status)
    try:
        baselines,ctrl = prepare(path,spec,out)
        status.update(status="running",baselines=baselines)
        write(out/"manifest.json",status)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(flight,spec,out,ctrl,stem,speed,label,amp,dt) for dt in spec["steps_s"]
                    for label,amp in spec["candidate_amplitudes_N"].items() for speed,stem in baselines.items()]
            for job in as_completed(jobs):
                name,row = job.result()
                status["new_flights"][name] = row
                write(out/"manifest.json",status)
                print(name,row["passed"],round(row["peak_m"],6),flush=True)
        status.update(refinement_consistent=summarize(spec,out,ctrl,baselines),status="completed")
    except Exception:
        status["status"]="failed"
        (out/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(out/"manifest.json",status)


if __name__=="__main__":
    main()
