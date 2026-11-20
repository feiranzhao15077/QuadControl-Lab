"""Replay the archived high-thrust law on the two-second pitch reversal."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_reserve import summarize
from pitch_equal_impulse import casepath
from pitch_reserve import ROOT, ReserveController, pitch, read, write
from pitch_reversal_speed import measure

SPEC = ROOT/"configs/pitch_4n_reversal.json"
RUN = ROOT/"runs/pitch_4n_reversal_v1"


def prepare(spec):
    ref = casepath(ROOT/spec["high_reference"], .001)
    plan = read(ref/"case_plan.json")
    start, stop = spec["central_reversal_s"]
    knots = plan["pitch_study"]["pitch_knots_s_deg"]
    if knots[3:5] != [[start, 10], [7, -10]] or plan["case"]["law"] != "high" or plan["reserve"]["cap_N"] != 4:
        raise ValueError("Unexpected archived reference")
    knots[4][0] = stop
    plan.update(study_id=spec["study_id"], date=spec["date"], budget=spec["budget"], experiment=spec)
    folders = [ROOT/s for s in spec["comparators_1ms"].values()]
    for folder in folders:
        other = read(folder/"case_plan.json")
        for key in ["source", "model", "module", "power", "task", "acceptance", "controller", "servo",
                    "response_horizon_s", "pitch_study"]:
            if plan[key] != other[key]:
                raise ValueError(f"Different {key} in comparator {folder.name}")
        if not (plan["case"]["slow"] and other["case"]["slow"]):
            raise ValueError("Servo mismatch")
    for archive in {p.parent for p in [ref, *folders]}:
        for rel, digest in read(archive/"input_hashes.json").items():
            if rel.endswith(".py") and hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() != digest:
                raise ValueError(f"Archived code differs: {rel}")
    pitch.archive(RUN, plan)
    hashes = read(RUN/"input_hashes.json")
    with zipfile.ZipFile(RUN/"source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as z:
        for path in [SPEC, *(d/"case_plan.json" for d in [ref,*folders])]:
            rel = path.relative_to(ROOT).as_posix()
            z.write(path, rel)
            hashes[rel] = hashlib.sha256(path.read_bytes()).hexdigest()
    for folder in [*folders, ref, casepath(ROOT/spec["high_reference"], .0005)]:
        for file in ["trajectory.npz", "controls.json", "summary.json"]:
            path = folder/file
            hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    write(RUN/"input_hashes.json", hashes)
    return plan


def fly(plan, dt):
    path = casepath(RUN/"high_slow", dt)
    with pitch.installed(), (RUN/(path.name+".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = ReserveController
        pitch.legacy.flight(plan, path, "C", dt, slow=True)
    write(path/"case_plan.json", plan)
    return path


def reversal_data(path, metrics, window):
    _, (time, pos, thrust, angle) = summarize(path)
    start, stop = window
    mask = (time >= start) & (time <= stop)
    rows = [r for r in read(path/"controls.json") if start <= r["time_s"] < stop]
    idx = np.rint(np.array([r["time_s"] for r in rows])/metrics["physics_dt_s"]).astype(int)
    actual = thrust[idx]*np.sin(np.deg2rad(angle[idx]))
    requested = np.array([r["requested_tail_x_N"] for r in rows])
    metrics["reversal"] = dict(min_angle_deg=float(angle[mask].min()), max_angle_deg=float(angle[mask].max()),
        angular_travel_deg=float(np.abs(np.diff(angle[mask])).sum()),
        force_rms_N=float(np.sqrt(np.mean((requested-actual)**2))),
        impulse_Ns=float(np.trapezoid(thrust[mask], time[mask])))
    return time, pos*100, angle


def plot(series, plan):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (position, hinge) = plt.subplots(2, 1, figsize=(8.6, 5.6), sharex=True, layout="constrained")
    for key,label,color,style in [("fixed_2p777","固定 2.777 N","#0072B2","--"),
                                  ("demand_2_to_4","按需 2–4 N","#AE4512","-."),
                                  ("fixed_4","固定 4 N","#00755A","-")]:
        t, displacement, angle = series[key]
        position.plot(t, displacement, label=label, c=color, ls=style, lw=1.9)
        hinge.plot(t, angle, c=color, ls=style, lw=1.8)
    limit = plan["acceptance"]["max_position_error_m"] * 100
    position.axhline(limit, color="#444", ls=":", lw=1.2, label=f"位置上限 {limit:g} cm")
    position.set_ylim(bottom=0)
    position.set_ylabel("距原位的距离（cm）")
    hinge.set_ylabel("实际尾桨转角（°）")
    hinge.set_xlabel("仿真时间（s），阴影为 +10° 至 −10° 换向")
    for ax in (position, hinge):
        ax.axvspan(*plan["experiment"]["central_reversal_s"], color="#718EA0", alpha=.12)
        ax.grid(axis="y", alpha=.22)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_xlim(0, plan["task"]["end_s"])
    position.legend(loc="upper left", ncol=2, fontsize=8)
    fig.suptitle("慢舵机 2 秒俯仰换向  |  Python 闭环轨迹，1 ms 步长")
    for ext in ["png","pdf"]:
        fig.savefig(ROOT/f"figures/pitch_4n_reversal.{ext}", dpi=160)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights=[])
    write(RUN/"manifest.json", status)
    try:
        plan = prepare(spec)
        trials = {}
        with ProcessPoolExecutor(max_workers=2) as pool:
            jobs = {pool.submit(fly, plan, dt):dt for dt in spec["physics_steps_s"]}
            for job in as_completed(jobs):
                path, dt = job.result(), jobs[job]
                status["new_flights"].append(path.name)
                write(RUN/"manifest.json", status)
                trials[dt] = measure(path, casepath(ROOT/spec["high_reference"], dt))
                write(path/"diagnostics.json", trials[dt])
                print(path.name, trials[dt]["passed"], trials[dt]["position_error_m"], trials[dt]["energy_J"], flush=True)
        first = casepath(RUN/"high_slow", .001)
        difference = pitch.compare_steps(plan, first, casepath(RUN/"high_slow", .0005))
        difference["same_gates"] = trials[.001]["failed_gates"] == trials[.0005]["failed_gates"]
        write(RUN/"refinement.json", difference)
        if not (difference["passed"] and difference["same_gates"]):
            raise ValueError("Step refinement requires review")
        paths = {k:ROOT/v for k,v in spec["comparators_1ms"].items()}
        paths["fixed_4"] = first
        results, series = {}, {}
        for key,path in paths.items():
            metrics = read(path/"diagnostics.json")
            series[key] = reversal_data(path, metrics, spec["central_reversal_s"])
            results[key] = metrics
        write(RUN/"comparison.json", results)
        plot(series, plan)
        status["status"] = "completed"
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json", status)


if __name__ == "__main__":
    main()
