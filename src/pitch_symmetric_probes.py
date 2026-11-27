"""Test whether the sign of a single tail-direction perturbation reverses the response."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_joint_dwell_turn import ROOT, JointController, audit, casepath, measure, pitch, read, samples, write, write_table

SPEC = ROOT/"configs/pitch_symmetric_probes.json"
RUN = ROOT/"runs/pitch_symmetric_probes_v1"


def reference(spec, prior, speed, node, sign, dt):
    if sign == 0:
        return casepath(ROOT/prior["baselines"][speed],dt)
    if sign > 0 and dt == spec["coarse_dt_s"]:
        return casepath(ROOT/spec["prior_run"]/f"probe{node}_{speed}",dt)
    label = "minus" if sign < 0 else "plus"
    return casepath(RUN/f"{label}{node}_{speed}",dt)


def coefficients(spec,prior,node,sign):
    values = np.zeros(len(prior["knots_s"])-2)
    if sign:
        values[node-1] = sign * spec["amplitude_N"]
    return values.tolist()


def prepare(spec,prior):
    parent = ROOT/spec["prior_run"]
    if read(parent/"manifest.json")["status"]!="completed" or spec["amplitude_N"]!=prior["probe_N"]:
        raise ValueError("Positive reference batch or amplitude mismatch")
    for rel,digest in read(parent/"input_hashes.json").items():
        if hashlib.sha256((ROOT/rel).read_bytes()).hexdigest()!=digest:
            raise ValueError(f"Historical batch input changed: {rel}")
    ctrl = read(reference(spec,prior,"nominal",0,0,.001)/"controller_plan.json")
    files = {SPEC,ROOT/spec["prior_spec"],parent/"manifest.json"}
    for speed in prior["baselines"]:
        base = reference(spec,prior,speed,0,0,.001)
        physical = read(base/"case_plan.json")
        for node in range(1,len(prior["knots_s"])-1):
            p = reference(spec,prior,speed,node,1,.001)
            expected = dict(knots_s=prior["knots_s"],correction_N=[0.,*coefficients(spec,prior,node,1),0.])
            if read(p/"case_plan.json") != physical or read(p/"controller_plan.json") != dict(ctrl,joint_dwell_turn=expected):
                raise ValueError("Historical positive perturbation is not matched")
            files.update(p/f for f in ("controller_plan.json","case_plan.json","vehicle.json","summary.json","controls.json","trajectory.npz"))
        for dt in (spec["coarse_dt_s"],spec["fine_dt_s"]):
            p = reference(spec,prior,speed,0,0,dt)
            if read(p/"controller_plan.json") != ctrl:
                raise ValueError("Unmatched controller model")
            files.update(p/f for f in ("controller_plan.json","case_plan.json","vehicle.json","summary.json","controls.json","trajectory.npz"))
    pitch.archive(RUN,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,prior_setup=prior,budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as archive:
        for p in (SPEC,ROOT/spec["prior_spec"]):
            archive.write(p,p.relative_to(ROOT).as_posix())
    hashes.update({p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
    write(RUN/"input_hashes.json",hashes)
    return ctrl


def fly(spec,prior,ctrl,speed,node,sign,dt):
    base = reference(spec,prior,speed,0,0,dt)
    p = reference(spec,prior,speed,node,sign,dt)
    if p.parent != RUN:
        raise ValueError("Cannot overwrite an archived reference")
    physical = read(base/"case_plan.json")
    coeff = coefficients(spec,prior,node,sign)
    model_plan = dict(ctrl,joint_dwell_turn=dict(knots_s=prior["knots_s"],correction_N=[0.,*coeff,0.]))
    write(RUN/(p.name+"_conditions.json"),dict(physical=physical,controller=model_plan))
    model = pitch.VectorPlant(model_plan,"C",False)
    def controller(plant):
        if model.servo is plant.servo or plant.servo != read(base/"vehicle.json")["servo"]:
            raise ValueError("Parent/child servo settings do not match")
        return JointController(model)
    with pitch.installed(), (RUN/(p.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        result = pitch.legacy.flight(physical,p,"C",dt,slow=False)
    write(p/"case_plan.json",physical)
    write(p/"controller_plan.json",model_plan)
    audit(base,p,prior["knots_s"],coeff,dt)
    return p.name,dict(speed=speed,node=node,amplitude_N=sign*spec["amplitude_N"],dt_s=dt,passed=result["task_passed"],
                       completed=result["completed"],peak_m=result["max_position_error_m"],abort_reason=result["abort_reason"])


def batch(pool,spec,prior,ctrl,status,cases,dt):
    jobs = [pool.submit(fly,spec,prior,ctrl,speed,node,sign,dt) for speed,node,sign in cases]
    for job in as_completed(jobs):
        label,row = job.result()
        status["new_flights"][label] = row
        write(RUN/"manifest.json",status)
        print(label,row["passed"],round(row["peak_m"],5),flush=True)


def paired_responses(spec,prior,speed,node):
    dt = spec["coarse_dt_s"]
    base,plus,minus = [samples(reference(spec,prior,speed,node,k,dt)) for k in (0,1,-1)]
    n = min(len(base),len(plus),len(minus))
    t = base[:n,0]
    if not np.array_equal(t,plus[:n,0]) or not np.array_equal(t,minus[:n,0]):
        raise ValueError("Asynchronous physical samples")
    onset = prior["knots_s"][node-1]
    before = t <= onset
    if any(np.max(abs(s[:n][before]-base[:n][before]))>1e-9 for s in (plus,minus)):
        raise ValueError("Paired trajectories already differ before this knot can act")
    fields = [(1,"x_m",1.),(4,"vx_mps",1.),(19,"hinge_deg",180./np.pi)]
    rows,readouts = [],[]
    for col,label,factor in fields:
        dp = (plus[:n,col]-base[:n,col])*factor
        dm = (minus[:n,col]-base[:n,col])*factor
        meta = dict(speed=speed,node=node,knot_s=prior["knots_s"][node],state=label)
        for start,end in spec["intervals_s"]:
            mask = (t>=start-1e-10)&(t<=end+1e-10)
            if not np.any(mask):
                continue
            a,b = dp[mask],dm[mask]
            norm_sum = np.linalg.norm(a)+np.linalg.norm(b)
            rows.append(dict(meta,start_s=start,end_requested_s=end,end_used_s=t[mask][-1],
                  plus_peak_abs=np.max(abs(a)),minus_peak_abs=np.max(abs(b)),
                  mirror_error_peak_abs=np.max(abs(a+b)),
                  mirror_error_ratio=np.linalg.norm(a+b)/norm_sum if norm_sum>0 else None))
        for ts in spec["readout_s"]:
            i = round(ts/dt)
            if i<n:
                readouts.append(dict(meta,time_s=ts,baseline=base[i,col]*factor,
                        plus_change=dp[i],minus_change=dm[i],mirror_error=dp[i]+dm[i]))
    return rows,readouts


def result(spec,prior,speed,node,sign,dt):
    p = reference(spec,prior,speed,node,sign,dt)
    row = measure(prior,p,speed,"zero" if not sign else f"{sign:+d} knot {node}",dt)
    summary = read(p/"summary.json")
    row.update(node=node,signed_correction_N=sign*spec["amplitude_N"],complete=summary["completed"],abort_reason=summary["abort_reason"])
    return row


def rank(rows):
    passes = sum(r["passed"] for r in rows)
    complete = sum(r["complete"] for r in rows)
    return (-passes,-int(next(r for r in rows if r["configuration"]=="nominal")["passed"]),-complete,
            max(r["max_displacement_m"] for r in rows) if complete==len(rows) else np.inf,abs(rows[0]["signed_correction_N"]))


def plot(spec,prior):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,axes = plt.subplots(3,1,figsize=(8,7),sharex=True,layout="constrained")
    for node,ax in enumerate(axes,1):
        b,p,m = [samples(reference(spec,prior,"slow15",node,k,spec["coarse_dt_s"])) for k in (0,1,-1)]
        n = min(len(b),len(p),len(m))
        t = b[:n,0]
        ax.axhline(0,color="#666",lw=.65)
        ax.plot(t,100*(m[:n,1]-b[:n,1]),label="负微调实际响应",color="#0072A8")
        ax.plot(t,-100*(p[:n,1]-b[:n,1]),"--",label="正微调响应取反",color="#AA461B")
        ax.axvspan(prior["knots_s"][node-1],prior["knots_s"][node+1],color="#829098",alpha=.14)
        ax.set(title=f'微调中心 {prior["knots_s"][node]:.2f} s',ylabel="前后位置变化（cm）")
        ax.grid(axis="y",alpha=.2)
        ax.spines[["right","top"]].set_visible(False)
    axes[0].legend(frameon=False,ncol=2)
    axes[-1].set(xlim=(5.25,12),xlabel="仿真时间（s），阴影为施加微调的时段")
    fig.suptitle("慢 15% 舵机，相对零改动轨迹的响应（1 ms 仿真，各面板纵轴独立）")
    fig.savefig(ROOT/"figures/pitch_symmetric_probes.png",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    prior = read(ROOT/spec["prior_spec"])
    speeds = list(prior["baselines"])
    nodes = range(1,len(prior["knots_s"])-1)
    coarse,fine = spec["coarse_dt_s"],spec["fine_dt_s"]
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",new_flights={},reused_parent=spec["prior_run"],baselines=prior["baselines"])
    write(RUN/"manifest.json",status)
    try:
        ctrl = prepare(spec,prior)
        with ProcessPoolExecutor(max_workers=4) as pool:
            batch(pool,spec,prior,ctrl,status,[(s,i,-1) for i in nodes for s in speeds],coarse)
            policies = [(0,0)]+[(i,k) for i in nodes for k in (1,-1)]
            trials = {key:[result(spec,prior,s,*key,coarse) for s in speeds] for key in policies}
            best = min(policies,key=lambda k:rank(trials[k]))
            if not all(r["complete"] for r in trials[best]):
                best = (0,0)
            write(RUN/"selection.json",dict(node=best[0],sign=best[1],rule=spec["ranking"],before_fine=True))
            rows = [r for group in trials.values() for r in group]
            symmetry,points = [],[]
            for s in speeds:
                for i in nodes:
                    series,values = paired_responses(spec,prior,s,i)
                    symmetry.extend(series)
                    points.extend(values)
            write_table(RUN/"symmetry.csv",symmetry)
            write_table(RUN/"readouts.csv",points)
            if best[1]:
                batch(pool,spec,prior,ctrl,status,[(s,*best) for s in speeds],fine)
        refined = {}
        for s in speeds:
            p,q = [reference(spec,prior,s,*best,dt) for dt in (coarse,fine)]
            diff = pitch.compare_steps(ctrl,p,q)
            diff["same_gates"] = read(p/"summary.json")["checks"]==read(q/"summary.json")["checks"]
            refined[s] = diff
            for key in dict.fromkeys([(0,0),best]):
                rows.append(result(spec,prior,s,*key,fine))
        write(RUN/"refinement.json",refined)
        write_table(RUN/"outcomes.csv",rows)
        plot(spec,prior)
        status.update(status="completed",selected_node=best[0],selected_sign=best[1],
                      refinement_consistent=all(r["passed"] and r["same_gates"] for r in refined.values()))
    except Exception:
        status["status"]="failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
