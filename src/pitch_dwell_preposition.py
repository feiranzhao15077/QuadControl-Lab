"""Test a vertical-tail preposition request only during the inter-turn dwell."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from pitch_double_reversal import ROOT, SequenceController, casepath, pitch, pitch_ticks, read, write, write_table
from pitch_rate_scaled_preview import outcome

SPEC = ROOT/"configs/pitch_dwell_preposition.json"
RUN = ROOT/"runs/pitch_dwell_preposition_v1"


class DwellController(SequenceController):
    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        fx, lookahead = super().pitch_tail_direction_request(t, x, requested_fx, tail)
        spec = self.p.plan["dwell_preposition"]
        start, end = spec["window_s"]
        if start < t < end:
            u = (t-start)/(end-start)
            weight = np.sin(np.pi*u)**2
            target = tail*np.sin(np.deg2rad(spec["target_deg"]))
            fx += weight*(target-fx)
        return float(fx), lookahead


def setup(spec):
    path = casepath(ROOT/spec["baselines"]["nominal"], spec["steps_s"][0])
    ctrl = read(path/"controller_plan.json")
    turns = ctrl["sequence"]["reversals_s"]
    if spec["window_s"] != [turns[0][1],turns[1][0]]:
        raise ValueError("Pulse window and inter-turn dwell do not match")
    inputs = {SPEC}
    for stem in spec["baselines"].values():
        parent = (ROOT/stem).parent
        for name, digest in read(parent/"input_hashes.json").items():
            if name.endswith(".py") and hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Archived code changed: {name}")
        for dt in spec["steps_s"]:
            path = casepath(ROOT/stem,dt)
            if read(path/"controller_plan.json") != ctrl or read(parent/"manifest.json")["status"] != "completed":
                raise ValueError("Reference incomplete or controller models differ")
            inputs.update(path/f for f in ("controller_plan.json","case_plan.json","vehicle.json","controls.json",
                                           "trajectory.npz","summary.json"))
    ctrl["dwell_preposition"] = spec
    pitch.archive(RUN, dict(ctrl,study_id=spec["study_id"],date=spec["date"],budget=spec["budget"]))
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as z:
        z.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    hashes.update({f.relative_to(ROOT).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs})
    write(RUN/"input_hashes.json",hashes)
    return ctrl


def fly(spec,ctrl,name,dt):
    old = casepath(ROOT/spec["baselines"][name],dt)
    physical = read(old/"case_plan.json")
    path = casepath(RUN/name,dt)
    write(RUN/(path.name+"_conditions.json"),dict(physical=physical,controller=ctrl))
    def controller(plant):
        model = pitch.VectorPlant(ctrl,"C",False)
        if model.servo is plant.servo or plant.servo != read(old/"vehicle.json")["servo"]:
            raise ValueError("Physical hinge differs from paired baseline or shares forecast state")
        return DwellController(model)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        summary = pitch.legacy.flight(physical,path,"C",dt,slow=False)
    write(path/"case_plan.json",physical)
    write(path/"controller_plan.json",ctrl)
    return path.name,summary["task_passed"]


def pair(spec,old,path,dt):
    base, rows = pitch_ticks(old), pitch_ticks(path)
    t = np.array([r["time_s"] for r in rows])
    times = np.array([r["time_s"] for r in base])
    n = min(len(t),len(times))
    if not np.array_equal(t[:n],times[:n]):
        raise ValueError("Control clocks differ")
    base,rows,t = base[:n],rows[:n],t[:n]
    start,end = spec["window_s"]
    weights = np.sin(np.pi*np.clip((t-start)/(end-start),0.,1.))**2
    raw = np.array([r["requested_tail_x_N"] for r in rows])
    ff = np.array([r["direction_request_x_N"]-r["requested_tail_x_N"] for r in base])
    force = (1-weights)*(raw+ff) + weights*np.sin(np.deg2rad(spec["target_deg"]))*[r["tail_target_N"] for r in rows]
    with np.load(old/"trajectory.npz") as archive, np.load(path/"trajectory.npz") as new:
        a,b = archive["samples"],new["samples"]
    checks = dict(prefix_max_abs=np.max(abs(a[:round(start/dt)+1]-b[:round(start/dt)+1])),
                  force_rule_error_N=np.max(abs(force-[r["direction_request_x_N"] for r in rows])),
                  tail_schedule_error_N=max(abs(r["tail_target_N"]-q["tail_target_N"]) for r,q in zip(rows,base)),
                  preview_error_s=max(abs(r["tail_angle_preview_s"]-q["tail_angle_preview_s"]) for r,q in zip(rows,base)))
    if max(checks.values())>1e-9:
        raise ValueError(f"Inconsistent paired physics/control: {checks}")
    count = min(len(a),len(b))
    origin = [0,0,read(old/"case_plan.json")["task"]["altitude_m"]]
    write(path/"paired_checks.json",dict(checks,common_end_s=b[count-1,0],
        common_peak_m={label:np.linalg.norm(s[:count,1:4]-origin,axis=1).max() for label,s in (("old",a),("new",b))}))


def measure(spec,path,name,variant,dt):
    row = outcome(path,name,variant)
    with np.load(path/"trajectory.npz") as f:
        s = f["samples"]
    plan = read(path/"case_plan.json")
    start,end = spec["window_s"]
    win = s[(start<=s[:,0]) & (s[:,0]<=end)]
    origin = [0,0,plan["task"]["altitude_m"]]
    attitude = Rotation.from_quat(win[:,[8,9,10,7]])
    desired = Rotation.from_euler("y",pitch.pitch_reference(start,plan))
    row.update(dwell_peak_m=np.max(np.linalg.norm(win[:,1:4]-origin,axis=1)),
               dwell_peak_attitude_deg=np.rad2deg((desired.inv()*attitude).magnitude()).max())
    for label,t in (("entry",end),("rate_onset_baseline",6.05),("exit",7.)):
        i = round(t/dt)
        for key,col,scale in (("x_m",1,1.),("vx_mps",4,1.),("hinge_deg",19,180/np.pi)):
            row[label+"_"+key] = s[i,col]*scale if i<len(s) else None
    return row


def plot(spec):
    fig,(hinge,pos) = plt.subplots(2,1,figsize=(8,5.8),layout="constrained")
    for stem,label,style,color in ((ROOT/spec["baselines"]["slow15"],"Fixed preview","--","#A04420"),
                                    (RUN/"slow15","Dwell preposition","-","#006DA8")):
        path = casepath(stem,.001)
        with np.load(path/"trajectory.npz") as f:
            s = f["samples"]
        hinge.plot(s[:,0],np.rad2deg(s[:,19]),style,c=color,label=label)
        origin = [0,0,read(path/"case_plan.json")["task"]["altitude_m"]]
        pos.plot(s[:,0],100*np.linalg.norm(s[:,1:4]-origin,axis=1),style,c=color,label=label)
    hinge.set(xlim=(5,7.25),ylabel="Actual hinge angle (deg)",xlabel="Simulation time (s)")
    pos.axhline(20,color="#505050",ls=":",label="20 cm limit")
    pos.set(xlim=(0,12),ylim=(0,None),ylabel="Distance from station (cm)",xlabel="Simulation time (s)")
    for ax in (hinge,pos):
        ax.axvspan(*spec["window_s"],color="#7F98A4",alpha=.16)
        ax.legend(frameon=False,ncol=3,fontsize=8)
        ax.grid(axis="y",alpha=.2)
        ax.spines[["right","top"]].set_visible(False)
    fig.suptitle("Inter-turn tail prepositioning | 15% slower hinge | 1 ms simulation")
    fig.savefig(ROOT/"figures/pitch_dwell_preposition.png",dpi=170)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    manifest = dict(status="running",new_flights={},baselines=spec["baselines"])
    write(RUN/"manifest.json",manifest)
    try:
        ctrl = setup(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,spec,ctrl,name,dt) for name in spec["baselines"] for dt in spec["steps_s"]]
            for job in as_completed(jobs):
                label,passed = job.result()
                manifest["new_flights"][label] = dict(task_passed=passed)
                write(RUN/"manifest.json",manifest)
                print(label,passed,flush=True)
        rows,refinement = [],{}
        for name,stem in spec["baselines"].items():
            paths = []
            for dt in spec["steps_s"]:
                path,old = casepath(RUN/name,dt),casepath(ROOT/stem,dt)
                paths.append(path)
                pair(spec,old,path,dt)
                rows.extend(measure(spec,p,name,kind,dt) for p,kind in ((old,"fixed188"),(path,"preposition")))
            diff = pitch.compare_steps(ctrl,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
            refinement[name] = diff
        write_table(RUN/"comparison.csv",rows)
        write(RUN/"refinement.json",refinement)
        plot(spec)
        manifest.update(status="completed",refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinement.values()))
    except Exception:
        manifest["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",manifest)


if __name__ == "__main__":
    main()
