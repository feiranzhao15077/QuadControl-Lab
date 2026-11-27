"""Freeze superposition predictions from separate flights, then run the joint correction."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_symmetric_probes import JointController, ROOT, audit, casepath, measure, pitch, read, samples, write, write_table

SPEC = ROOT/"configs/pitch_two_knot_additivity.json"
RUN = ROOT/"runs/pitch_two_knot_additivity_v1"


def source(spec,prior,speed,node,dt):
    stem = ROOT/prior["baselines"][speed] if node==0 else ROOT/spec["source_run"]/f"minus{node}_{speed}"
    return casepath(stem,dt)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def crossing(t,values,threshold):
    hits = np.flatnonzero(values>threshold)
    return float(t[hits[0]]) if len(hits) else None


def prepare(spec,prior):
    parent = ROOT/spec["source_run"]
    selected = read(parent/"selection.json")
    if (read(parent/"manifest.json")["status"]!="completed" or (selected["node"],selected["sign"])!=(2,-1)
            or prior["knots_s"]!=spec["knots_s"]):
        raise ValueError("Historical single-knot setup differs")
    for rel,code_hash in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT/rel)!=code_hash:
            raise ValueError(f"Historical implementation changed: {rel}")
    coarse,fine = spec["steps_s"]
    ctrl = read(source(spec,prior,"nominal",0,coarse)/"controller_plan.json")
    inputs = {SPEC,ROOT/spec["source_spec"],parent/"manifest.json",parent/"selection.json"}
    forecasts = {}
    for speed in prior["baselines"]:
        for dt,nodes in ((coarse,(0,1,2)),(fine,(0,2))):
            zero = source(spec,prior,speed,0,dt)
            physical = read(zero/"case_plan.json")
            for node in nodes:
                path = source(spec,prior,speed,node,dt)
                expected = ctrl
                if node:
                    values = [0.]*len(spec["knots_s"])
                    values[node] = spec["interior_corrections_N"][node-1]
                    expected = dict(ctrl,joint_dwell_turn=dict(knots_s=spec["knots_s"],correction_N=values))
                if read(path/"controller_plan.json")!=expected or read(path/"case_plan.json")!=physical:
                    raise ValueError("Reference controller/plant mismatch")
                inputs.update(path/file for file in ("case_plan.json","controller_plan.json","vehicle.json","summary.json",
                                                      "trajectory.npz","controls.json"))
        origin = np.array([0,0,ctrl["task"]["altitude_m"]])
        base,s1,s2 = [samples(source(spec,prior,speed,node,coarse)) for node in (0,1,2)]
        n = min(map(len,(base,s1,s2)))
        t = base[:n,0]
        if not all(np.array_equal(t,s[:n,0]) for s in (s1,s2)):
            raise ValueError("Single reference clocks differ")
        # Superpose Cartesian states and the unwrapped, physically bounded hinge angle.
        cols = [1,2,3,4,5,6,19]
        a,b,c = (s[:n,cols] for s in (base,s1,s2))
        estimate = a+(b-a)+(c-a)
        path = RUN/f"frozen_forecast_{speed}.npz"
        np.savez_compressed(path,time_s=t,position_m=estimate[:,:3],velocity_mps=estimate[:,3:6],hinge_rad=estimate[:,6])
        distance = np.linalg.norm(estimate[:,:3]-origin,axis=1)
        forecasts[speed] = dict(file=path.name,sha256=digest(path),duration_s=t[-1],
                              peak_m=distance.max(),peak_time_s=t[np.argmax(distance)],
                              first_crossing_s=crossing(t,distance,ctrl["acceptance"]["max_position_error_m"]))
    write(RUN/"frozen_predictions.json",forecasts)
    pitch.archive(RUN,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as z:
        z.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    inputs.add(ROOT/read(ROOT/spec["source_spec"])["prior_spec"])
    hashes.update({f.relative_to(ROOT).as_posix():digest(f) for f in inputs})
    write(RUN/"input_hashes.json",hashes)
    print("frozen peaks (m)",{k:round(v["peak_m"],5) for k,v in forecasts.items()},flush=True)
    return ctrl


def fly(spec,prior,ctrl,speed,dt):
    old = source(spec,prior,speed,0,dt)
    path = casepath(RUN/speed,dt)
    physical = read(old/"case_plan.json")
    coeff = spec["interior_corrections_N"]
    model_plan = dict(ctrl,joint_dwell_turn=dict(knots_s=spec["knots_s"],correction_N=[0.,*coeff,0.]))
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=model_plan))
    model = pitch.VectorPlant(model_plan,"C",False)
    def controller(plant):
        if plant.servo is model.servo or plant.servo!=read(old/"vehicle.json")["servo"]:
            raise ValueError("Unmatched physical or shared servo model")
        return JointController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        r = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",model_plan)
    audit(old,path,spec["knots_s"],coeff,dt)
    return path.name,dict(passed=r["task_passed"],complete=r["completed"],peak_m=r["max_position_error_m"],
                          abort_reason=r["abort_reason"],failed_gates=[k for k,v in r["checks"].items() if not v])


def compare(spec,prior,speed,ctrl,ax):
    dt = spec["steps_s"][0]
    rec = read(RUN/"frozen_predictions.json")[speed]
    file = RUN/rec["file"]
    if digest(file)!=rec["sha256"]:
        raise ValueError("Prediction changed after freeze")
    a = samples(casepath(RUN/speed,dt))
    with np.load(file) as f:
        n = min(len(a),len(f["time_s"]))
        t,p,v,h = (f[k][:n] for k in ("time_s","position_m","velocity_mps","hinge_rad"))
        if not np.array_equal(t,a[:n,0]):
            raise ValueError("Planned and actual timestamps differ")
    a = a[:n]
    origin = [0,0,ctrl["task"]["altitude_m"]]
    distance = np.linalg.norm(a[:,1:4]-origin,axis=1)
    forecast_distance = np.linalg.norm(p-origin,axis=1)
    dp,dv,dh = a[:,1:4]-p,a[:,4:7]-v,np.rad2deg(a[:,19]-h)
    zero,first,best = [samples(source(spec,prior,speed,node,dt))[:n] for node in (0,1,2)]
    pre = t<=spec["knots_s"][1]
    if np.max(abs(a[pre]-first[pre]))>1e-9:
        raise ValueError("Joint flight differs from first-only flight before second input begins")
    summary = dict(speed=speed,common_end_s=t[-1],common_zero_peak_m=np.linalg.norm(zero[:,1:4]-origin,axis=1).max(),
                  common_first_peak_m=np.linalg.norm(first[:,1:4]-origin,axis=1).max(),
                  common_best_single_peak_m=np.linalg.norm(best[:,1:4]-origin,axis=1).max(),
                  common_forecast_peak_m=forecast_distance.max(),common_combo_peak_m=distance.max(),
                  common_combo_peak_time_s=t[np.argmax(distance)],common_forecast_peak_time_s=t[np.argmax(forecast_distance)],
                  first_x_error_over_threshold_s=crossing(t,abs(dp[:,0]),spec["diagnostic_x_error_m"]),
                  max_time_aligned_x_error_m=max(abs(dp[:,0])))
    phases,points = [],[]
    for start,end in spec["windows_s"]:
        mask = (t>=start-1e-10)&(t<=end+1e-10)
        if mask.any():
            phases.append(dict(speed=speed,start_s=start,end_requested_s=end,end_used_s=t[mask][-1],
                    forecast_peak_m=max(forecast_distance[mask]),actual_peak_m=max(distance[mask]),
                    x_rmse_m=np.sqrt(np.mean(dp[mask,0]**2)),x_max_abs_m=max(abs(dp[mask,0])),
                    vx_rmse_mps=np.sqrt(np.mean(dv[mask,0]**2)),vx_max_abs_mps=max(abs(dv[mask,0])),
                    hinge_max_abs_deg=max(abs(dh[mask]))))
    for ts in spec["checkpoints_s"]:
        i = round(ts/dt)
        if i<n:
            points.append(dict(speed=speed,t_s=t[i],forecast_x_m=p[i,0],actual_x_m=a[i,1],
                        forecast_vx_mps=v[i,0],actual_vx_mps=a[i,4],
                        forecast_hinge_deg=np.rad2deg(h[i]),actual_hinge_deg=np.rad2deg(a[i,19])))
    ax.plot(t,100*np.linalg.norm(best[:,1:4]-origin,axis=1),":",c="#666",label="5.90 秒单点仿真")
    ax.plot(t,100*forecast_distance,"--",c="#AB491D",label="单点相加预测")
    ax.plot(t,100*distance,c="#006AA1",label="双点闭环仿真")
    ax.axhline(100*ctrl["acceptance"]["max_position_error_m"],ls="-.",lw=1,c="#534C4A",label="20 cm 上限")
    ax.axvspan(spec["knots_s"][0],spec["knots_s"][-2],color="#808F99",alpha=.15)
    ax.spines[["top","right"]].set_visible(False)
    ax.set(title="名义舵机速度" if speed=="nominal" else "舵机速度降低 15%",ylabel="距原位（cm）",ylim=(0,None))
    ax.grid(axis="y",alpha=.2)
    return summary,phases,points


def main():
    spec = read(SPEC)
    prior = read(ROOT/read(ROOT/spec["source_spec"])["prior_spec"])
    RUN.mkdir(exist_ok=False)
    status = dict(status="preparing",new_flights={},source_run=spec["source_run"],baselines=prior["baselines"])
    write(RUN/"manifest.json",status)
    try:
        ctrl = prepare(spec,prior)
        status.update(status="running",predictions_sha256=digest(RUN/"frozen_predictions.json"))
        write(RUN/"manifest.json",status)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,spec,prior,ctrl,speed,dt) for speed in prior["baselines"] for dt in spec["steps_s"]]
            for job in as_completed(jobs):
                name,r = job.result()
                status["new_flights"][name] = r
                write(RUN/"manifest.json",status)
                print(name,r["passed"],round(r["peak_m"],5),flush=True)
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        fig,axes = plt.subplots(2,1,sharex=True,figsize=(8,5.7),layout="constrained")
        comparisons,phases,points,outcomes,refined = [],[],[],[],{}
        for ax,speed in zip(axes,prior["baselines"],strict=True):
            row,seg,pts = compare(spec,prior,speed,ctrl,ax)
            comparisons.append(row)
            phases.extend(seg)
            points.extend(pts)
            paths = []
            for dt in spec["steps_s"]:
                path = casepath(RUN/speed,dt)
                paths.append(path)
                for node,label in ((0,"zero"),(1,"first_single"),(2,"best_single")):
                    if dt==spec["steps_s"][0] or node!=1:
                        outcomes.append(measure(prior,source(spec,prior,speed,node,dt),speed,label,dt))
                outcomes.append(measure(prior,path,speed,"joint",dt))
            diff = pitch.compare_steps(ctrl,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"]==read(paths[1]/"summary.json")["checks"]
            refined[speed] = diff
        axes[0].legend(frameon=False,ncol=2,fontsize=8)
        axes[-1].set(xlabel="仿真时间（s），阴影为微调时段",xlim=(0,ctrl["task"]["end_s"]))
        fig.savefig(ROOT/"figures/pitch_two_knot_additivity.png",dpi=170)
        plt.close(fig)
        for name,rows in (("common_comparison",comparisons),("interaction_by_phase",phases),("checkpoints",points),("outcomes",outcomes)):
            write_table(RUN/(name+".csv"),rows)
        write(RUN/"refinement.json",refined)
        status.update(status="completed",refinement_consistent=all(v["passed"] and v["same_gates"] for v in refined.values()))
    except Exception:
        status["status"]="failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
