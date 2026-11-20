"""Fly two consecutive pitch reversals and measure both against the original station."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from analyze_stationary_pitch import audit
from pitch_attribution_1p25s import measure
from pitch_angle_preview import ROOT, PreviewController, casepath, pitch, read, write

SPEC = ROOT/"configs/pitch_double_reversal.json"
RUN = ROOT/"runs/pitch_double_reversal_v1"


class SequenceController(PreviewController):
    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        plan = self.p.plan
        start, end = plan["sequence"]["reversals_s"][1]
        cap = (end-start)*plan["preview"]["horizon_cap_fraction_of_reversal"]
        if t < start-cap or plan["preview_policy"] == "zero":
            return super().pitch_tail_direction_request(t, x, requested_fx, tail)
        if t >= end:
            return requested_fx, 0.
        lead = min(plan["preview"]["matched_horizon_s"], cap)
        now = pitch.pitch_reference(max(t,start), plan)
        later = pitch.pitch_reference(np.clip(t+lead,start,end), plan)
        return float(requested_fx-self.p.mass*self.p.g*(np.sin(later)-np.sin(now))), lead


def reference_cases(spec):
    mirror = ROOT/spec["prior_mirror_batch"]
    if read(mirror/"manifest.json")["status"] != "completed":
        raise ValueError("Archived single reversals incomplete")
    for rel,digest in read(mirror/"input_hashes.json").items():
        if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest()!=digest:
            raise ValueError(f"Archived source changed: {rel}")
    sources = read(mirror/"plan.json")["mirror"]["sources"]
    plans = {}
    inputs = [SPEC, mirror/"comparison.csv"]
    for name, stem in sources.items():
        first = casepath(ROOT/stem,spec["steps_s"][0])
        plan = read(first/"case_plan.json")
        if plan["preview_policy"] not in ("zero","fixed_matched") or plan["preview"]["central_reversal_s"] != spec["reversals_s"][0]:
            raise ValueError("Unexpected single-reversal rule")
        for dt in spec["steps_s"]:
            for ref in [casepath(ROOT/stem,dt), casepath(mirror/name,dt)]:
                inputs.extend(ref/f for f in ("controls.json","trajectory.npz","case_plan.json","summary.json"))
        plan["pitch_study"]["pitch_knots_s_deg"] = spec["reference_knots_s_deg"]
        plan.update(study_id=spec["study_id"], budget=spec["budget"], sequence=spec)
        plans[name] = plan
    pitch.archive(RUN,plans["tail_preview"])
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip","a",zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    for f in inputs:
        hashes[f.relative_to(ROOT).as_posix()] = hashlib.sha256(f.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json",hashes)
    return plans,sources


def pitch_ticks(path):
    return [r for r in read(path/"controls.json") if r["mode"] == "prescribed_pitch"]


def validate_sequence(plan, path, up, down, dt):
    rows = pitch_ticks(path)
    single = pitch_ticks(up)
    period = plan["task"]["control_dt_s"]
    times = np.array([r["time_s"] for r in rows])
    if not np.array_equal(times,[r["time_s"] for r in single[:len(rows)]]):
        raise ValueError("Control clocks differ")
    expect_h = np.zeros(len(rows))
    expect_fx = np.zeros(len(rows))
    turns = plan["sequence"]["reversals_s"]
    # Compare only the scheduled feedforward term. Each flight keeps its own feedback.
    for (start,end), reference in zip(turns,[single,pitch_ticks(down)]):
        cap = (end-start)*plan["preview"]["horizon_cap_fraction_of_reversal"]
        ref = {round(r["time_s"]/period):r for r in reference}
        for i in np.flatnonzero((times>=start-cap) & (times<end)):
            r = ref[round((times[i]-start+turns[0][0])/period)]
            expect_h[i] = r["tail_angle_preview_s"]
            expect_fx[i] = r["direction_request_x_N"]-r["requested_tail_x_N"]
    def max_abs(a):
        return float(np.max(np.abs(a)))
    lead = plan["preview"]["matched_horizon_s"] if plan["preview_policy"] == "fixed_matched" else 0.
    with np.load(path/"trajectory.npz") as actual, np.load(up/"trajectory.npz") as old:
        new, previous = actual["samples"], old["samples"]
        n = min(round((turns[1][0]-lead)/dt)+1,len(new),len(previous))
        prefix_error = max_abs(new[:n]-previous[:n])
    return dict(state_prefix_error=prefix_error,
                lead_error_s=max_abs(expect_h-np.array([r["tail_angle_preview_s"] for r in rows])),
                feedforward_error_N=max_abs(expect_fx-np.array([r["direction_request_x_N"]-r["requested_tail_x_N"] for r in rows])),
                thrust_schedule_error_N=max_abs([r["tail_target_N"]-s["tail_target_N"] for r,s in zip(rows,single)]))


def fly(plan,name,stem,dt):
    up = casepath(ROOT/stem,dt)
    down = casepath(ROOT/plan["sequence"]["prior_mirror_batch"]/name,dt)
    vehicle = read(up/"summary.json")
    path = casepath(RUN/name,dt)
    write(RUN/(path.name+"_conditions.json"),plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x",encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = SequenceController
        s = pitch.legacy.flight(plan,path,vehicle["group"],dt,slow=vehicle["slow"])
    write(path/"case_plan.json",plan)
    physics = audit(path)
    checks = validate_sequence(plan,path,up,down,dt)
    write(path/"checks.json",dict(physics=physics,sequence=checks))
    if not physics["passed"] or max(checks.values()) > 1e-9:
        raise ValueError(f"Audit failed for {path.name}")
    return path.name,s["task_passed"],s["max_position_error_m"]


def segments(path, plan, turns, name, task):
    with np.load(path/"trajectory.npz") as f:
        states = f["samples"]
    t = states[:,0]
    xyz = states[:,1:4]-[0.,0.,plan["task"]["altitude_m"]]
    dist = np.linalg.norm(xyz,axis=1)
    dt = read(path/"summary.json")["physics_dt_s"]
    output = []
    for label,(start,end) in turns:
        i = round(start/dt)
        if i >= len(states):
            continue
        row = dict(configuration=name,task=task,dt_s=dt,turn=label,start_s=start,end_s=end,
                   entry_displacement_m=float(dist[i]),entry_forward_m=float(xyz[i,0]),
                   entry_speed_mps=float(np.linalg.norm(states[i,4:7])),entry_vx_mps=float(states[i,4]),
                   entry_tail_angle_deg=float(np.rad2deg(states[i,19])),entry_tail_rate_deg_s=float(np.rad2deg(states[i,20])))
        for j,w in enumerate(states[i,14:19]):
            row[f"entry_motor_{j}_radps"] = float(w)
        for key,stop in [("turn",end),("turn_and_hold",end+plan["sequence"]["dwell_s"])]:
            mask = (t>=start) & (t<=stop)
            peak = np.flatnonzero(mask)[np.argmax(dist[mask])]
            row[key+"_peak_m"] = float(dist[peak])
            row[key+"_peak_time_s"] = float(t[peak])
        row["end_displacement_m"] = float(dist[round(end/dt)]) if t[-1]>=end else None
        output.append(row)
    return output


def write_table(path,rows):
    with path.open("w",newline="",encoding="utf-8") as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot(paths,plan):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei","SimHei","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig,axes = plt.subplots(3,1,figsize=(8.3,6.4),layout="constrained",sharex=True)
    names = ["普通四旋翼","尾桨按当前指令转向","尾桨提前 169.5 ms 转向"]
    for ax,path,name in zip(axes,paths,names):
        with np.load(path/"trajectory.npz") as f:
            states = f["samples"]
        pos = np.linalg.norm(states[:,1:4]-[0.,0.,plan["task"]["altitude_m"]],axis=1)
        scale,unit = (1,"m") if name==names[0] else (100,"cm")
        ax.plot(states[:,0],pos*scale,c="#006BA4",lw=1.8)
        ax.axhline(scale*plan["acceptance"]["max_position_error_m"],c="#AE4E17",ls="--",lw=1.1,label="20 cm 上限")
        for start,end in plan["sequence"]["reversals_s"]:
            ax.axvspan(start,end,color="#8EA5AD",alpha=.25,zorder=-1)
        ax.set(ylabel=f"距原位（{unit}）",title=name,ylim=(0,None),xlim=(0,plan["task"]["end_s"]))
        ax.spines[["right","top"]].set_visible(False)
        ax.grid(axis="y",alpha=.2)
    axes[-1].legend(loc="upper right",frameon=False,fontsize=8)
    axes[-1].set_xlabel("仿真时间（s），阴影为两次俯仰换向")
    fig.suptitle("连续两次 1.25 秒原地俯仰换向（1 ms 仿真）")
    for ext in ("png","pdf"):
        fig.savefig(ROOT/f"figures/pitch_double_reversal.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running",flights={})
    write(RUN/"manifest.json",status)
    try:
        plans,sources = reference_cases(spec)
        with ProcessPoolExecutor(max_workers=3) as pool:
            jobs = [pool.submit(fly,plan,name,sources[name],dt)
                    for dt in spec["steps_s"] for name,plan in plans.items()]
            for job in as_completed(jobs):
                case,passed,peak = job.result()
                status["flights"][case] = dict(task_passed=passed,max_displacement_m=peak)
                write(RUN/"manifest.json",status)
                print(case,passed,f"{peak:.6f} m",flush=True)
        whole,phases,refined = [],[],{}
        for name,plan in plans.items():
            paths = [casepath(RUN/name,dt) for dt in spec["steps_s"]]
            for dt,path in zip(spec["steps_s"],paths):
                row = measure(path,name)
                for key in ("at_reversal_start_m","at_reversal_end_m","reversal_tail_impulse_Ns"):
                    row["first_"+key] = row.pop(key)
                whole.append(row)
                turns = spec["reversals_s"]
                phases.extend(segments(path,plan,enumerate(turns,1),name,"continuous"))
                for j,ref in enumerate((ROOT/sources[name],ROOT/spec["prior_mirror_batch"]/name),1):
                    phases.extend(segments(casepath(ref,dt),plan,[(j,turns[0])],name,"isolated"))
            diff = pitch.compare_steps(plan,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
            refined[name] = diff
        write_table(RUN/"comparison.csv",whole)
        write_table(RUN/"phases.csv",phases)
        write(RUN/"refinement.json",refined)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step-size consistency needs review")
        plot([casepath(RUN/k,.001) for k in ("quad","tail_current","tail_preview")],plans["tail_preview"])
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__=="__main__":
    main()
