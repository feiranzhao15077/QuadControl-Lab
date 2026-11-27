"""Matched single-amplitude change on the two previously combined tail knots."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import pitch_ticks
from pitch_two_knot_additivity import JointController, ROOT, audit, casepath, crossing, digest, pitch, read, samples, write, write_table

SPEC = ROOT/"configs/pitch_two_knot_amplitude.json"
RUN = ROOT/"runs/pitch_two_knot_amplitude_v1"


def prepare(spec):
    parent = ROOT/spec["parent"]
    previous = read(ROOT/spec["parent_spec"])
    record = read(parent/"manifest.json")
    if record["status"]!="completed" or previous["interior_corrections_N"]!=[spec["old_N"],spec["old_N"],0.]:
        raise ValueError("Historical amplitude/flight mismatch")
    for rel,value in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT/rel)!=value:
            raise ValueError(f"Implementation changed: {rel}")
    baseline = record["baselines"]
    ctrl = read(casepath(ROOT/baseline["nominal"],spec["steps_s"][0])/"controller_plan.json")
    knots = previous["knots_s"]
    old_law = dict(knots_s=knots,correction_N=[0.,*previous["interior_corrections_N"],0.])
    inputs = {SPEC,ROOT/spec["parent_spec"],parent/"manifest.json"}
    for speed,stem in baseline.items():
        for dt in spec["steps_s"]:
            zero = casepath(ROOT/stem,dt)
            old = casepath(parent/speed,dt)
            if (read(zero/"controller_plan.json")!=ctrl or read(old/"controller_plan.json")!=dict(ctrl,joint_dwell_turn=old_law)
                    or read(zero/"case_plan.json")!=read(old/"case_plan.json")):
                raise ValueError("Vehicle, task or controller differs between references")
            for path in (zero,old):
                inputs.update(path/f for f in ("case_plan.json","controller_plan.json","vehicle.json","summary.json","trajectory.npz","controls.json"))
    pitch.archive(RUN,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,
                           parent_conditions=previous,budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as z:
        z.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    hashes.update({f.relative_to(ROOT).as_posix():digest(f) for f in inputs})
    write(RUN/"input_hashes.json",hashes)
    return baseline,ctrl,knots


def fly(spec,ctrl,knots,baseline,speed,dt):
    zero = casepath(ROOT/baseline[speed],dt)
    path = casepath(RUN/speed,dt)
    physical = read(zero/"case_plan.json")
    coeff = [spec["new_N"],spec["new_N"],0.]
    new = dict(ctrl,joint_dwell_turn=dict(knots_s=knots,correction_N=[0.,*coeff,0.]))
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=new))
    model = pitch.VectorPlant(new,"C",False)
    def controller(plant):
        if plant.servo is model.servo or plant.servo!=read(zero/"vehicle.json")["servo"]:
            raise ValueError("Physical/forecast servo mismatch")
        return JointController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        r = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",new)
    audit(zero,path,knots,coeff,dt)
    return path.name,dict(complete=r["completed"],passed=r["task_passed"],peak_m=r["max_position_error_m"],
                 failed=[k for k,v in r["checks"].items() if not v],abort_reason=r["abort_reason"])


def measure(path,spec,speed,amp,dt,common):
    plan = read(path/"case_plan.json")
    r = read(path/"summary.json")
    s = samples(path)
    t,x = s[:,0],s[:,1]
    origin = [0.,0.,plan["task"]["altitude_m"]]
    distance = np.linalg.norm(s[:,1:4]-origin,axis=1)
    cap = plan["acceptance"]["max_position_error_m"]
    start,end = spec["early_window_s"]
    early = (t>=start-1e-10)&(t<=end+1e-10)
    low = np.flatnonzero(early)[np.argmin(x[early])]
    early_rear = crossing(t[early],-x[early],cap)
    i = round(end/dt)
    ticks = pitch_ticks(path)
    at_end = next((row for row in ticks if abs(row["time_s"]-end)<1e-9),None)
    cross = crossing(t,distance,cap)
    return dict(speed=speed,amplitude_N=amp,dt_s=dt,source=path.relative_to(ROOT).as_posix(),
         complete=r["completed"],passed=r["task_passed"],duration_s=t[-1],abort_reason=r["abort_reason"],
         failed_gates=",".join(k for k,v in r["checks"].items() if not v),
         peak_m=max(distance),peak_s=t[np.argmax(distance)],common_end_s=t[common-1],common_peak_m=max(distance[:common]),
         first_crossing_s=cross,first_cross_x_m=x[round(cross/dt)] if cross is not None else None,
         first_rear_x_cross_s=crossing(t,-x,cap),first_forward_x_cross_s=crossing(t,x,cap),
         early_covered_to_s=t[early][-1],early_min_x_m=x[low],early_min_time_s=t[low],early_rear_margin_m=cap+x[low],
         early_peak_distance_m=max(distance[early]),early_rear_cross_s=early_rear,
         x_7s_m=x[i] if i<len(s) else None,vx_7s_mps=s[i,4] if i<len(s) else None,
         actual_hinge_7s_deg=np.rad2deg(s[i,19]) if i<len(s) else None,
         requested_hinge_7s_deg=np.rad2deg(at_end["desired_angle_rad"]) if at_end else None,
         final_window_position_m=r["final_position_error_m"],final_window_speed_mps=r["final_speed_mps"],
         final_window_tilt_deg=r["final_tilt_deg"],task_pitch_window_attitude_deg=r["max_attitude_tracking_error_deg"],
         peak_W=r["peak_power_W"],electrical_J=r["electrical_energy_J"])


def report(spec,ctrl,baseline):
    rows,refined = [],{}
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,(early,full) = plt.subplots(2,1,figsize=(8,6),layout="constrained")
    for speed,stem in baseline.items():
        paths = []
        for dt in spec["steps_s"]:
            group = [(0.,casepath(ROOT/stem,dt)),(spec["old_N"],casepath(ROOT/spec["parent"]/speed,dt)),
                     (spec["new_N"],casepath(RUN/speed,dt))]
            paths.append(group[-1][1])
            common = min(round(read(path/"summary.json")["duration_s"]/dt)+1 for _,path in group)
            for (amp,path),style,color in zip(group,(":","--","-"),("#555","#A54A25","#006CA4")):
                rows.append(measure(path,spec,speed,amp,dt,common))
                if speed=="slow15" and dt==spec["steps_s"][0]:
                    s = samples(path)
                    for ax in (early,full):
                        ax.plot(s[:,0],s[:,1]*100,ls=style,color=color,label=f"{amp:.2f} N")
        diff = pitch.compare_steps(ctrl,*paths)
        diff["same_gates"] = read(paths[0]/"summary.json")["checks"]==read(paths[1]/"summary.json")["checks"]
        refined[speed] = diff
    for ax in (early,full):
        ax.axvspan(5.25,6.45,color="#8C9CA6",alpha=.13)
        ax.axhline(20,c="#666",ls="-.",lw=.9)
        ax.axhline(-20,c="#666",ls="-.",lw=.9)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.18)
        ax.set(ylabel="前后位置（cm）",xlabel="仿真时间（s）")
    early.set(xlim=(5.25,7.35),ylim=(-23,35),title="换向前后，向前为正")
    early.legend(frameon=False,ncol=3)
    full.set(xlim=(0,ctrl["task"]["end_s"]),title="全程与恢复")
    fig.suptitle("慢 15% 舵机，三种早期修正幅度（1 ms 闭环仿真）")
    fig.savefig(ROOT/"figures/pitch_two_knot_amplitude.png",dpi=170)
    plt.close(fig)
    write_table(RUN/"comparison.csv",rows)
    write(RUN/"refinement.json",refined)
    return all(r["passed"] and r["same_gates"] for r in refined.values())


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="preparing",new_flights={},parent=spec["parent"])
    write(RUN/"manifest.json",status)
    try:
        baseline,ctrl,knots = prepare(spec)
        status.update(status="running",baselines=baseline)
        write(RUN/"manifest.json",status)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,spec,ctrl,knots,baseline,speed,dt) for speed in baseline for dt in spec["steps_s"]]
            for job in as_completed(jobs):
                name,result = job.result()
                status["new_flights"][name] = result
                write(RUN/"manifest.json",status)
                print(name,result["passed"],result["peak_m"],flush=True)
        status.update(refinement_consistent=report(spec,ctrl,baseline),status="completed")
    except Exception:
        status["status"]="failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
