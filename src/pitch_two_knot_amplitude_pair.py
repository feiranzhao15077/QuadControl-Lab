"""Paired physical simulations at two further amplitudes of the early tail correction."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_two_knot_amplitude import JointController, ROOT, audit, casepath, digest, measure, pitch, read, samples, write, write_table

SPEC = ROOT/"configs/pitch_two_knot_amplitude_pair.json"
RUN = ROOT/"runs/pitch_two_knot_amplitude_pair_v1"


def prepare(spec):
    parent = ROOT/spec["reference_run"]
    old = read(ROOT/spec["reference_spec"])
    record = read(parent/"manifest.json")
    if (record["status"]!="completed" or old["new_N"]!=spec["reference_amplitude_N"]
            or old["early_window_s"]!=spec["early_window_s"] or old["steps_s"]!=spec["steps_s"]):
        raise ValueError("Historical experiment differs from paired protocol")
    for rel,stored in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT/rel)!=stored:
            raise ValueError(f"Historical code changed: {rel}")
    baselines = record["baselines"]
    ctrl = read(casepath(ROOT/baselines["nominal"],spec["steps_s"][0])/"controller_plan.json")
    knots = read(ROOT/old["parent_spec"])["knots_s"]
    amp = spec["reference_amplitude_N"]
    law = dict(knots_s=knots,correction_N=[0.,amp,amp,0.,0.])
    inputs = {SPEC,ROOT/spec["reference_spec"],ROOT/old["parent_spec"],parent/"manifest.json"}
    for speed,stem in baselines.items():
        for dt in spec["steps_s"]:
            ref,zero = casepath(parent/speed,dt),casepath(ROOT/stem,dt)
            if (read(ref/"controller_plan.json")!=dict(ctrl,joint_dwell_turn=law)
                    or read(zero/"controller_plan.json")!=ctrl or read(ref/"case_plan.json")!=read(zero/"case_plan.json")):
                raise ValueError("Reference plant or controller mismatch")
            for folder in (ref,zero):
                inputs.update(folder/f for f in ("case_plan.json","controller_plan.json","vehicle.json","summary.json","trajectory.npz","controls.json"))
    pitch.archive(RUN,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,knots_s=knots,budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    hashes.update({p.relative_to(ROOT).as_posix():digest(p) for p in inputs})
    write(RUN/"input_hashes.json",hashes)
    return baselines,ctrl,knots


def fly(baselines,ctrl,knots,speed,label,amp,dt):
    zero = casepath(ROOT/baselines[speed],dt)
    path = casepath(RUN/f"{label}_{speed}",dt)
    physical = read(zero/"case_plan.json")
    coeff = [amp,amp,0.]
    model_plan = dict(ctrl,joint_dwell_turn=dict(knots_s=knots,correction_N=[0.,*coeff,0.]))
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=model_plan))
    model = pitch.VectorPlant(model_plan,"C",False)
    def controller(plant):
        if model.servo is plant.servo or plant.servo!=read(zero/"vehicle.json")["servo"]:
            raise ValueError("Forecast/physical actuator mismatch")
        return JointController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        r = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",model_plan)
    audit(zero,path,knots,coeff,dt)
    return path.name,dict(speed=speed,amplitude_N=amp,dt_s=dt,passed=r["task_passed"],complete=r["completed"],
                          peak_m=r["max_position_error_m"],abort_reason=r["abort_reason"],
                          failed=[k for k,v in r["checks"].items() if not v])


def excursion(s,end_turn):
    forward = backward = forward_t = backward_t = None
    start = np.searchsorted(s[:,0],end_turn-1e-10)
    if start < len(s):
        i = start+np.argmax(s[start:,1])
        forward_t,forward = s[i,:2]
        if i+1<len(s):
            j = i+1+np.argmin(s[i+1:,1])
            backward_t,backward = s[j,:2]
    return dict(post_turn_max_x_m=forward,post_turn_max_x_time_s=forward_t,
                subsequent_min_x_m=backward,subsequent_min_x_time_s=backward_t)


def analyze(spec,ctrl,baseline,knots):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,axes = plt.subplots(2,1,figsize=(8,5.7),sharex=True,layout="constrained")
    rows,refined = [],{}
    for (speed,_),ax in zip(baseline.items(),axes,strict=True):
        for dt in spec["steps_s"]:
            cases = [(spec["reference_amplitude_N"],casepath(ROOT/spec["reference_run"]/speed,dt))]
            cases.extend((amp,casepath(RUN/f"{label}_{speed}",dt)) for label,amp in spec["candidate_amplitudes_N"].items())
            common = min(round(read(path/"summary.json")["duration_s"]/dt)+1 for _,path in cases)
            for (amp,path),color,style in zip(cases,("#555555","#A2471F","#006DA8"),(":","--","-"),strict=True):
                s = samples(path)
                row = measure(path,spec,speed,amp,dt,common)
                rows.append(row|excursion(s,spec["early_window_s"][1]))
                if dt == spec["steps_s"][0]:
                    ax.plot(s[:,0],100*s[:,1],ls=style,color=color,label=f"{amp:.2f} N")
        for label in spec["candidate_amplitudes_N"]:
            paths = [casepath(RUN/f"{label}_{speed}",dt) for dt in spec["steps_s"]]
            diff = pitch.compare_steps(ctrl,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"]==read(paths[1]/"summary.json")["checks"]
            refined[f"{label}_{speed}"] = diff
        cap = 100*ctrl["acceptance"]["max_position_error_m"]
        for y in (-cap,cap):
            ax.axhline(y,c="#666",ls="-.",lw=.8)
        ax.axvspan(knots[0],knots[-2],color="#8493A0",alpha=.14)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.18)
        ax.set(ylabel="前后位置（cm）",title="名义舵机速度" if speed=="nominal" else "舵机速度降低 15%")
    axes[0].legend(frameon=False,ncol=3)
    axes[-1].set(xlim=(0,ctrl["task"]["end_s"]),xlabel="仿真时间（s），正值向前，阴影为早期修正时段")
    fig.suptitle("两处固定时刻、三档修正的闭环轨迹（1 ms 仿真）")
    fig.savefig(ROOT/"figures/pitch_two_knot_amplitude_pair.png",dpi=165)
    plt.close(fig)
    write_table(RUN/"comparison.csv",rows)
    write(RUN/"refinement.json",refined)
    return all(v["passed"] and v["same_gates"] for v in refined.values())


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="preparing",reference_run=spec["reference_run"],new_flights={})
    write(RUN/"manifest.json",status)
    try:
        baseline,ctrl,knots = prepare(spec)
        status.update(status="running",baselines=baseline)
        write(RUN/"manifest.json",status)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,baseline,ctrl,knots,speed,label,amp,dt) for dt in spec["steps_s"]
                    for label,amp in spec["candidate_amplitudes_N"].items() for speed in baseline]
            for job in as_completed(jobs):
                name,r = job.result()
                status["new_flights"][name] = r
                write(RUN/"manifest.json",status)
                print(name,r["passed"],round(r["peak_m"],5),flush=True)
        status.update(refinement_consistent=analyze(spec,ctrl,baseline,knots),status="completed")
    except Exception:
        status["status"]="failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
