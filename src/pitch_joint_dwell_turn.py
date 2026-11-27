"""Plan a common dwell/reversal correction with finite differences of closed-loop flights."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linprog

from pitch_dwell_preposition import ROOT, SequenceController, casepath, measure, pitch, pitch_ticks, read, write, write_table

SPEC = ROOT/"configs/pitch_joint_dwell_turn.json"
RUN = ROOT/"runs/pitch_joint_dwell_turn_v1"


def correction(t, knots, coeff):
    if t <= knots[0] or t >= knots[-1]:
        return 0.
    i = int(np.searchsorted(knots,t,side="right"))-1
    u = (t-knots[i])/(knots[i+1]-knots[i])
    w = .5*(1.-np.cos(np.pi*u))
    return (1.-w)*coeff[i]+w*coeff[i+1]


class JointController(SequenceController):
    def pitch_tail_direction_request(self,t,x,requested_fx,tail):
        base,h = super().pitch_tail_direction_request(t,x,requested_fx,tail)
        plan = self.p.plan["joint_dwell_turn"]
        return base+correction(t,plan["knots_s"],plan["correction_N"]),h


def prepare(spec):
    ctrl = read(casepath(ROOT/spec["baselines"]["nominal"],.001)/"controller_plan.json")
    inputs = {SPEC}
    for stem in spec["baselines"].values():
        parent = (ROOT/stem).parent
        if read(parent/"manifest.json")["status"] != "completed":
            raise ValueError("Incomplete baseline")
        for rel,digest in read(parent/"input_hashes.json").items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Baseline source changed: {rel}")
        for dt in spec["steps_s"]:
            p = casepath(ROOT/stem,dt)
            if read(p/"controller_plan.json") != ctrl:
                raise ValueError("Controller plan mismatch")
            inputs.update(p/f for f in ("trajectory.npz","controls.json","case_plan.json","controller_plan.json","summary.json","vehicle.json"))
    pitch.archive(RUN,dict(ctrl,study_id=spec["study_id"],date=spec["date"],experiment=spec,budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as z:
        z.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    hashes.update({f.relative_to(ROOT).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs})
    write(RUN/"input_hashes.json",hashes)
    return ctrl


def fly(spec,ctrl,case,dt):
    variant,name,coeff = case
    old = casepath(ROOT/spec["baselines"][name],dt)
    path = casepath(RUN/(variant+"_"+name),dt)
    physical = read(old/"case_plan.json")
    model_plan = dict(ctrl,joint_dwell_turn=dict(knots_s=spec["knots_s"],correction_N=[0.,*coeff,0.]))
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=model_plan))
    model = pitch.VectorPlant(model_plan,"C",False)
    def controller(plant):
        if plant.servo is model.servo or plant.servo != read(old/"vehicle.json")["servo"]:
            raise ValueError("Simulated physical/assumed servo mismatch")
        return JointController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        s = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",model_plan)
    return path.name,dict(variant=variant,plant=name,dt_s=dt,coeff_N=coeff,passed=s["task_passed"],
               complete=s["completed"],reason=s["abort_reason"],peak_m=s["max_position_error_m"],
               failed=[k for k,v in s["checks"].items() if not v])


def batch(pool,spec,ctrl,status,trials,dt):
    jobs = [pool.submit(fly,spec,ctrl,trial,dt) for trial in trials]
    for job in as_completed(jobs):
        name,record = job.result()
        status["flights"][name] = record
        write(RUN/"manifest.json",status)
        print(name,record["passed"],round(record["peak_m"],4),flush=True)


def samples(path):
    with np.load(path/"trajectory.npz") as f:
        return f["samples"]


def plan_step(spec,ctrl):
    knots = spec["knots_s"]
    plant = pitch.VectorPlant(ctrl,"C",False)
    indices = np.rint(np.arange(knots[0],spec["fit_end_s"]+.0001,spec["sample_s"])/.001).astype(int)
    hin = round(spec["handover_s"]/.001)
    trim = np.rad2deg(np.arcsin(-plant.mass*plant.g*np.sin(pitch.pitch_reference(spec["handover_s"],ctrl))/4.))
    traces = {}
    n_axes = len(knots)-2
    for name,stem in spec["baselines"].items():
        paths = [casepath(ROOT/stem,.001)]+[casepath(RUN/f"probe{i+1}_{name}",.001) for i in range(n_axes)]
        traces[name] = [samples(p) for p in paths]
    support = min(len(s) for group in traces.values() for s in group)
    ids = indices[indices<support]
    if not len(ids) or ids[-1] < round(knots[-1]/.001):
        raise ValueError("Probe support is insufficient for joint linearization")

    def features(s):
        x,v = s[ids,1],s[ids,4]
        bound = ctrl["acceptance"]["max_position_error_m"]
        y = np.r_[x/bound,(x+spec["position_lookahead_s"]*v)/bound]
        if hin < support:
            y = np.r_[y,s[hin,4]/spec["handover_speed_scale_mps"],
                      (np.rad2deg(s[hin,19])-trim)/spec["angle_scale_deg"]]
        return y

    y,derivatives = [],[]
    for group in traces.values():
        baseline = features(group[0])
        y.extend(baseline)
        derivatives.extend(np.column_stack([(features(s)-baseline)/spec["probe_N"] for s in group[1:]]))
    y = np.asarray(y)
    J = np.asarray(derivatives)
    # Unknowns: knot corrections, worst absolute tracking feature, absolute knot corrections.
    A = np.column_stack((J,-np.ones(len(y)),np.zeros((len(y),n_axes))))
    negative = A.copy()
    negative[:,:n_axes] *= -1
    reg = np.column_stack((np.eye(n_axes),np.zeros(n_axes),-np.eye(n_axes)))
    reg_negative = reg.copy()
    reg_negative[:,:n_axes] *= -1
    sol = linprog(np.r_[np.zeros(n_axes),1.,np.full(n_axes,1e-4)],
                  A_ub=np.vstack((A,negative,reg,reg_negative)),b_ub=np.r_[-y,y,np.zeros(2*n_axes)],
                  bounds=[(-spec["trust_N"],spec["trust_N"])]*n_axes+[(0,None)]*(n_axes+1),method="highs")
    if not sol.success:
        raise ValueError(sol.message)
    coeff = sol.x[:n_axes]
    prediction = dict(correction_N=coeff.tolist(),trim_deg=trim,fit_end_used_s=float(ids[-1]*.001),
                      handover_included=bool(hin<support),baseline_objective=np.max(np.abs(y)),
                      predicted_full_objective=np.max(np.abs(y+J@coeff)),
                      predicted_half_objective=np.max(np.abs(y+J@(coeff*.5))),solver=sol.message)
    write(RUN/"fit.json",prediction)
    np.savez_compressed(RUN/"linearization.npz",baseline_features=y,derivative_per_N=J,sample_indices_1ms=ids)
    return coeff


def rank(status,variant,coeff,spec):
    records = [status["flights"][casepath(RUN/(variant+"_"+n),.001).name] for n in spec["baselines"]]
    return (-sum(r["passed"] for r in records),-int(next(r for r in records if r["plant"]=="nominal")["passed"]),
            max(r["peak_m"]/0.2 if r["complete"] else np.inf for r in records),float(np.abs(coeff).sum()))


def audit(old,path,knots,coeff,dt):
    prior,current = pitch_ticks(old),pitch_ticks(path)
    times = [r["time_s"] for r in current]
    n = min(len(current),len(prior))
    if times[:n] != [r["time_s"] for r in prior[:n]]:
        raise ValueError("Different control clocks")
    start = round(knots[0]/dt)+1
    a,b = samples(old),samples(path)
    if min(len(a),len(b)) < start:
        raise ValueError("No data at correction onset")
    checks = dict(prefix_max=float(np.max(abs(a[:start]-b[:start]))),
                  schedule_N=max(abs(r["tail_target_N"]-o["tail_target_N"]) for r,o in zip(current,prior)),
                  horizon_s=max(abs(r["tail_angle_preview_s"]-o["tail_angle_preview_s"]) for r,o in zip(current,prior)),
                  command_error_N=max(abs((r["direction_request_x_N"]-r["requested_tail_x_N"])-
                      (o["direction_request_x_N"]-o["requested_tail_x_N"])-
                      correction(r["time_s"],knots,[0.,*coeff,0.])) for r,o in zip(current,prior)))
    if max(checks.values())>1e-9:
        raise ValueError(f"Paired checks failed: {checks}")
    write(path/"paired_checks.json",checks)


def plot(spec,selected):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(2,1,figsize=(8,5.6),sharex=True,layout="constrained")
    for ax,(name,stem) in zip(axes,spec["baselines"].items()):
        for p,label,style,c in ((casepath(ROOT/stem,.001),"原控制器","--","#a44a20"),
                 (casepath(RUN/f"{selected}_{name}",.001),"联合规划","-","#006ca5")):
            s = samples(p)
            origin = [0,0,read(p/"case_plan.json")["task"]["altitude_m"]]
            ax.plot(s[:,0],100*np.linalg.norm(s[:,1:4]-origin,axis=1),style,c=c,label=label)
        ax.axvspan(spec["knots_s"][0],spec["knots_s"][-1],color="#839599",alpha=.15)
        ax.axhline(20,ls=":",color="#444",label="20 cm 上限")
        ax.set(ylabel="距原位（cm）",title="舵机名义速度" if name=="nominal" else "舵机速度参数降低 15%",ylim=(0,None))
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.2)
    axes[0].legend(frameon=False,ncol=3)
    axes[1].set(xlabel="仿真时间（s），阴影为允许修改尾桨方向的时段",xlim=(0,12))
    fig.savefig(ROOT/"figures/pitch_joint_dwell_turn.png",dpi=170)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",flights={},baselines=spec["baselines"])
    write(RUN/"manifest.json",status)
    try:
        ctrl = prepare(spec)
        basis = spec["probe_N"]*np.eye(len(spec["knots_s"])-2)
        with ProcessPoolExecutor(max_workers=4) as pool:
            batch(pool,spec,ctrl,status,[(f"probe{i+1}",n,c.tolist()) for i,c in enumerate(basis) for n in spec["baselines"]],.001)
            step = plan_step(spec,ctrl)
            candidates = {name:(step*f).tolist() for name,f in zip(("full","half"),spec["line_fractions"],strict=True)}
            batch(pool,spec,ctrl,status,[(name,n,c) for name,c in candidates.items() for n in spec["baselines"]],.001)
            best = min(candidates,key=lambda k:rank(status,k,candidates[k],spec))
            write(RUN/"selection.json",dict(selected=best,coefficients=candidates,
                ranking_policy=spec["selection"],chosen_before_half_step=True))
            status["selected"] = best
            batch(pool,spec,ctrl,status,[(best,n,candidates[best]) for n in spec["baselines"]],.0005)
        rows,refined = [],{}
        for n,stem in spec["baselines"].items():
            paths = []
            for dt in spec["steps_s"]:
                old,p = casepath(ROOT/stem,dt),casepath(RUN/(best+"_"+n),dt)
                paths.append(p)
                audit(old,p,spec["knots_s"],candidates[best],dt)
                rows.extend(measure(spec,path,n,label,dt) for path,label in ((old,"fixed188"),(p,best)))
            refined[n]=pitch.compare_steps(ctrl,*paths)
            refined[n]["same_gates"]=read(paths[0]/"summary.json")["checks"]==read(paths[1]/"summary.json")["checks"]
        write_table(RUN/"comparison.csv",rows)
        write(RUN/"refinement.json",refined)
        plot(spec,best)
        status.update(status="completed",refinement_consistent=all(r["passed"] and r["same_gates"] for r in refined.values()))
    except Exception:
        status["status"]="failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__ == "__main__":
    main()
