"""Compare the original quad, current-direction tail and archived preview tail."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from analyze_stationary_pitch import audit
from pitch_angle_preview import ROOT, PreviewController, casepath, pitch, read, verify_direction, write
from pitch_boost_timing import recorded_commands

SPEC = ROOT / "configs/pitch_attribution_1p25s.json"
RUN = ROOT / "runs/pitch_attribution_1p25s_v1"


def prepare(spec):
    reference = ROOT / spec["reference"]
    parent = reference.parent
    if read(parent/"manifest.json")["status"] != "completed":
        raise ValueError("Reference batch is incomplete")
    fingerprints = read(parent/"input_hashes.json")
    for rel, digest in fingerprints.items():
        if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Frozen implementation has changed: {rel}")
    coarse, fine = [casepath(reference, dt) for dt in spec["steps_s"]]
    plan = read(coarse/"case_plan.json")
    if (plan != read(fine/"case_plan.json") or plan["preview_policy"] != "fixed_matched"
            or plan["pitch_study"]["pitch_knots_s_deg"][3:5] != [[4,10], [5.25,-10]]):
        raise ValueError("Unexpected archived maneuver")
    plan.update(study_id=spec["study_id"], budget=spec["budget"], attribution=spec)
    pitch.archive(RUN, plan)
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC, SPEC.relative_to(ROOT).as_posix())
    inputs = [SPEC, parent/"refinement.json"]
    for ref in (coarse, fine):
        inputs.extend(ref/name for name in ("case_plan.json", "summary.json", "controls.json",
                                            "trajectory.npz", "vehicle.json", "checks.json"))
    for path in inputs:
        hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return plan


def run_case(template, name, group, dt):
    slow = group == "C"
    plan = dict(template, preview_policy="zero",
                case=dict(template["case"], name=name, group=group, slow=slow))
    ref = casepath(ROOT/plan["attribution"]["reference"], dt)
    path = casepath(RUN/name, dt)
    write(RUN/(path.name+"_conditions.json"), plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = PreviewController
        summary = pitch.legacy.flight(plan, path, group, dt, slow=slow)
    write(path/"case_plan.json", plan)
    checks = audit(path)
    with np.load(path/"trajectory.npz") as trace:
        states = trace["samples"]
    clock, thrust_cmd = recorded_commands(path)
    if slow:
        direction, _ = verify_direction(plan, path, states, dt)
        old_clock, old_cmd = recorded_commands(ref)
        if not np.array_equal(clock, old_clock[:len(clock)]):
            raise ValueError("Control times differ")
        direction["command_magnitude_error_N"] = float(np.max(abs(thrust_cmd-old_cmd[:len(clock)])))
        with np.load(ref/"trajectory.npz") as saved:
            old = saved["samples"]
        plant = pitch.VectorPlant(plan, group, slow)
        direction["delivered_magnitude_error_N"] = float(np.max(abs(plant.kt[4]*(states[:,18]**2-old[:len(states),18]**2))))
        before = plan["preview"]["central_reversal_s"][0]-plan["preview"]["matched_horizon_s"]
        prefix = states[:,0] <= before
        direction["prefix_error"] = float(np.max(abs(states[prefix]-old[:len(states)][prefix])))
    else:
        direction = dict(max_tail_speed_rad_s=float(np.max(abs(states[:,18]))),
                         max_tail_command_N=float(np.max(abs(thrust_cmd))))
    write(path/"attribution_checks.json", dict(physics=checks, configuration=direction))
    if not checks["passed"] or max(direction.values()) > 1e-9:
        raise ValueError(f"Physical or configuration verification failed for {path.name}")
    return path.name, summary["task_passed"]


def measure(path, name):
    plan = read(path/"case_plan.json")
    s = read(path/"summary.json")
    p = pitch.VectorPlant(plan, s["group"], s["slow"])
    with np.load(path/"trajectory.npz") as trace:
        states = trace["samples"]
    t = states[:,0]
    distance = np.linalg.norm(states[:,1:4]-[0,0,plan["task"]["altitude_m"]], axis=1)
    first = np.flatnonzero(distance > plan["acceptance"]["max_position_error_m"])
    start, end = plan["preview"]["central_reversal_s"]
    mask = (start <= t) & (t <= end)
    inertia = p.I0 + p.module(0.)[0]
    return dict(configuration=name, dt_s=s["physics_dt_s"], source=path.relative_to(ROOT).as_posix(),
                passed=s["task_passed"], failed_gates=",".join(k for k,v in s["checks"].items() if not v),
                duration_s=s["duration_s"], max_displacement_m=float(distance.max()), peak_time_s=float(t[distance.argmax()]),
                first_over_20cm_s=float(t[first[0]]) if len(first) else None,
                at_reversal_start_m=float(np.interp(start,t,distance)) if t[-1]>=start else None,
                at_reversal_end_m=float(np.interp(end,t,distance)) if t[-1]>=end else None,
                max_attitude_error_deg=s["max_attitude_tracking_error_deg"], peak_W=s["peak_power_W"],
                energy_J=s["electrical_energy_J"], final_window_pos_m=s["final_position_error_m"],
                reversal_tail_impulse_Ns=float(np.trapezoid(p.kt[4]*states[mask,18]**2,t[mask])) if t[-1]>=end else None,
                mass_kg=p.mass, cg_x_m=float(p.cg[0]), pitch_inertia_kgm2=float(inertia[1,1]))


def plot(rows, plan):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    fig, (all_cases, active) = plt.subplots(2,1,figsize=(8.6,5.9),layout="constrained",sharex=True)
    labels = {"quad":("普通四旋翼","#444",":"), "tail_current":("尾桨按当前指令转向","#AF4A14","--"),
              "tail_preview":("尾桨提前 169.5 ms 转向","#0072B2","-")}
    for row in rows:
        if row["dt_s"] != .001:
            continue
        name = row["configuration"]
        label, color, style = labels[name]
        with np.load(ROOT/row["source"]/"trajectory.npz") as trace:
            states = trace["samples"]
        pos = np.linalg.norm(states[:,1:4]-[0,0,plan["task"]["altitude_m"]],axis=1)
        all_cases.plot(states[:,0],pos,label=label,c=color,ls=style,lw=1.9)
        if name != "quad":
            active.plot(states[:,0],100*pos,c=color,ls=style,lw=1.9)
    limit = plan["acceptance"]["max_position_error_m"]
    for ax, scale, unit in [(all_cases,1,"m"), (active,100,"cm")]:
        ax.axvspan(*plan["preview"]["central_reversal_s"],color="#7B9097",alpha=.13,zorder=-1)
        ax.axhline(limit*scale,ls="-.",color="#777",lw=1,label="20 cm 上限")
        ax.set(ylabel=f"距原位的距离（{unit}）",ylim=(0,None),xlim=(0,plan["task"]["end_s"]))
        ax.grid(axis="y",alpha=.2)
        ax.spines[["top","right"]].set_visible(False)
    all_cases.legend(frameon=False,fontsize=8,ncol=2)
    active.set_title("两种尾桨规则的局部放大",fontsize=10)
    active.set_xlabel("仿真时间（s）")
    fig.suptitle("同一 1.25 秒原地俯仰换向的三组对照（1 ms 轨迹）")
    for ext in ("png","pdf"):
        fig.savefig(ROOT/f"figures/pitch_attribution_1p25s.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights={}, reused=[])
    write(RUN/"manifest.json", status)
    try:
        plan = prepare(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(run_case, plan, name, group, dt) for dt in spec["steps_s"]
                    for name, group in spec["new_cases"].items()]
            for job in as_completed(jobs):
                name, passed = job.result()
                status["new_flights"][name] = dict(task_passed=passed)
                write(RUN/"manifest.json", status)
                print(name, passed, flush=True)
        rows = []
        refinements = {}
        sources = {name:RUN/name for name in spec["new_cases"]}
        sources["tail_preview"] = ROOT/spec["reference"]
        for name, stem in sources.items():
            paths = [casepath(stem, dt) for dt in spec["steps_s"]]
            pair = [measure(path, name) for path in paths]
            rows.extend(pair)
            if name == "tail_preview":
                status["reused"] = [r["source"] for r in pair]
                diff = read(stem.parent/"refinement.json")["fixed_matched"]
            else:
                diff = pitch.compare_steps(plan, *paths)
            refinements[name] = dict(diff, same_gates=pair[0]["failed_gates"] == pair[1]["failed_gates"])
        write(RUN/"refinement.json", refinements)
        with (RUN/"comparison.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        if not all(diff["passed"] and diff["same_gates"] for diff in refinements.values()):
            raise ValueError("Step-size comparison requires review")
        plot(rows, plan)
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
