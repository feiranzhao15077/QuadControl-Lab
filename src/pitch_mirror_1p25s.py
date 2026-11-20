"""Pair opposite prescribed pitch sequences on three frozen configurations."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import csv
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from analyze_stationary_pitch import audit
from pitch_angle_preview import ROOT, PreviewController, casepath, pitch, read, write
from pitch_attribution_1p25s import measure

SPEC = ROOT/"configs/pitch_mirror_1p25s.json"
RUN = ROOT/"runs/pitch_mirror_1p25s_v1"


def prepare(spec):
    parent = ROOT/spec["source_batch"]
    if read(parent/"manifest.json")["status"] != "completed":
        raise ValueError("Incomplete reference batch")
    for rel, digest in read(parent/"input_hashes.json").items():
        if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Archived code changed: {rel}")
    plans = {}
    inputs = [SPEC, parent/"comparison.csv"]
    for name, stem in spec["sources"].items():
        coarse, fine = [casepath(ROOT/stem, dt) for dt in spec["steps_s"]]
        plan = read(coarse/"case_plan.json")
        if plan != read(fine/"case_plan.json"):
            raise ValueError(f"Reference plans differ across steps: {name}")
        for path in (coarse, fine):
            inputs.extend(path/f for f in ("case_plan.json", "controls.json", "summary.json", "trajectory.npz"))
        knots = plan["pitch_study"]["pitch_knots_s_deg"]
        if [[t,-angle] for t,angle in knots] != spec["reference_knots_s_deg"]:
            raise ValueError("Expected exact mirror of all reference knots")
        plan["pitch_study"]["pitch_knots_s_deg"] = spec["reference_knots_s_deg"]
        plan.update(study_id=spec["study_id"], budget=spec["budget"], mirror=spec)
        plans[name] = plan
    pitch.archive(RUN, plans["tail_preview"])
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        for path in inputs:
            rel = path.relative_to(ROOT).as_posix()
            if path == SPEC or path.name == "case_plan.json":
                archive.write(path, rel)
            hashes[rel] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return plans


def compare_commands(plan, path, source):
    def controls(folder):
        return [r for r in read(folder/"controls.json") if r["mode"] == "prescribed_pitch"]
    mirror, original = controls(path), controls(source)
    common = min(len(mirror), len(original))
    def values(rows, key):
        return np.asarray([r[key] for r in rows[:common]])
    t = values(mirror, "time_s")
    if not np.array_equal(t, values(original, "time_s")):
        raise ValueError("Control clocks differ")
    def pitch_command(rows):
        matrix = values(rows, "desired_rotation")
        return np.arctan2(matrix[:,0,2],matrix[:,0,0])
    def correction(rows):
        return values(rows, "direction_request_x_N") - values(rows, "requested_tail_x_N")
    def peak_abs(x):
        return float(np.max(np.abs(x)))
    with np.load(path/"trajectory.npz") as new, np.load(source/"trajectory.npz") as old:
        states, baseline = new["samples"], old["samples"]
    n = min(len(states),len(baseline))
    if not np.array_equal(states[:n,0],baseline[:n,0]):
        raise ValueError("Plant clocks differ")
    before = states[:n,0] <= plan["pitch_study"]["pitch_window_s"][0]
    checks = dict(
        prefix_error=peak_abs(states[:n][before]-baseline[:n][before]),
        pitch_antisymmetry_rad=peak_abs(pitch_command(mirror)+pitch_command(original)),
        horizon_difference_s=peak_abs(values(mirror,"tail_angle_preview_s")-values(original,"tail_angle_preview_s")),
        correction_antisymmetry_N=peak_abs(correction(mirror)+correction(original)),
        magnitude_command_difference_N=peak_abs(values(mirror,"tail_target_N")-values(original,"tail_target_N")))
    return checks


def flight(plan, name, dt):
    spec = plan["mirror"]
    old = casepath(ROOT/spec["sources"][name], dt)
    # The archived vehicle identifier determines the physical configuration.
    vehicle = read(old/"summary.json")
    path = casepath(RUN/name, dt)
    write(RUN/(path.name+"_conditions.json"), plan)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = PreviewController
        s = pitch.legacy.flight(plan, path, vehicle["group"], dt, slow=vehicle["slow"])
    write(path/"case_plan.json", plan)
    physical = audit(path)
    paired = compare_commands(plan, path, old)
    write(path/"checks.json", dict(physics=physical, paired=paired))
    if not physical["passed"] or max(paired.values()) > 1e-9:
        raise ValueError(f"Physics or command comparison failed: {path.name}")
    return path.name, s["task_passed"], s["max_position_error_m"]


def plot(rows, plan):
    labels = {"quad":"普通四旋翼", "tail_current":"尾桨按当前指令转向", "tail_preview":"尾桨提前 169.5 ms"}
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(3,1,figsize=(8.4,7.2),layout="constrained",sharex=True)
    for ax,(name,title) in zip(axes,labels.items()):
        scale, unit = (1, "m") if name == "quad" else (100, "cm")
        for row in rows:
            if row["dt_s"] != .001 or row["configuration"] != name:
                continue
            with np.load(ROOT/row["source"]/"trajectory.npz") as f:
                states = f["samples"]
            original = row["sequence"] == "up_first"
            ax.plot(states[:,0],scale*states[:,1],c="#AF4A14" if original else "#0072B2",
                    ls="--" if original else "-",lw=1.8,label="先抬头" if original else "先低头")
        ax.axvspan(*plan["preview"]["central_reversal_s"],color="#718C94",alpha=.14,zorder=-2)
        ax.set(ylabel=f"前后位移（{unit}）",title=title,xlim=(0,plan["task"]["end_s"]))
        ax.axhline(0,c="#777",lw=.7)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.22)
    axes[0].legend(loc="upper right",ncol=2,frameon=False)
    axes[-1].set_xlabel("仿真时间（s），阴影为 1.25 秒中央换向")
    fig.suptitle("先抬头和先低头时，机身沿前后方向的位置（1 ms 仿真）")
    for ext in ("png","pdf"):
        fig.savefig(ROOT/f"figures/pitch_mirror_1p25s.{ext}",dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights={}, archived_pairs=[])
    write(RUN/"manifest.json", status)
    try:
        plans = prepare(spec)
        with ProcessPoolExecutor(max_workers=3) as pool:
            jobs = [pool.submit(flight, plan, name, dt) for dt in spec["steps_s"] for name,plan in plans.items()]
            for job in as_completed(jobs):
                case, passed, peak = job.result()
                status["new_flights"][case] = dict(task_passed=passed,max_displacement_m=peak)
                write(RUN/"manifest.json", status)
                print(case,passed,f"{peak:.6f} m",flush=True)
        rows, refined = [], {}
        for name, stem in spec["sources"].items():
            mirrors = [casepath(RUN/name,dt) for dt in spec["steps_s"]]
            for dt, path in zip(spec["steps_s"],mirrors):
                source = casepath(ROOT/stem,dt)
                rows.extend([dict(sequence="up_first", **measure(source,name)),
                             dict(sequence="down_first", **measure(path,name))])
                status["archived_pairs"].append(source.relative_to(ROOT).as_posix())
            diff = pitch.compare_steps(plans[name],*mirrors)
            diff["same_gates"] = read(mirrors[0]/"summary.json")["checks"] == read(mirrors[1]/"summary.json")["checks"]
            refined[name] = diff
        write(RUN/"refinement.json", refined)
        with (RUN/"comparison.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        if not all(v["passed"] and v["same_gates"] for v in refined.values()):
            raise ValueError("Step refinement requires review")
        plot(rows,plans["tail_preview"])
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
