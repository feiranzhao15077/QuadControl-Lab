"""Analyze whole-flight costs and delivered actuator states on saved pitch trials."""
import csv
import hashlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_stationary_pitch import audit
from pitch_reserve import ROOT, RUN, SPEC, load_plan, pitch, read, write


def summarize(path):
    summary = read(path / "summary.json")
    plan = read(path / "case_plan.json")
    states = np.load(path / "trajectory.npz")["samples"]
    logs = [r for r in read(path / "controls.json") if r.get("mode") == "prescribed_pitch"]
    time = states[:, 0]
    x = states[:, 1:]
    plant = pitch.VectorPlant(plan, "C", summary["slow"])
    thrust = plant.kt[4] * x[:, 17]**2
    angle = x[:, 18]
    start, stop = plan["pitch_study"]["pitch_window_s"]
    interval = (time >= start) & (time <= stop)
    positions = np.linalg.norm(x[:, :3] - [0., 0., plan["task"]["altitude_m"]], axis=1)
    control_times = np.array([r["time_s"] for r in logs])
    at_control = np.rint(control_times / summary["physics_dt_s"]).astype(int)
    requested = np.array([r["requested_tail_x_N"] for r in logs])
    target_angle = np.array([r["desired_angle_rad"] for r in logs])
    command = np.array([r["tail_target_N"] for r in logs])
    schedule_error = 0.
    if "reserve" in plan:
        rule = plan["reserve"]
        u = np.clip(np.minimum(control_times-start, stop-control_times)/rule["transition_s"], 0., 1.)
        cap = rule["base_N"] + (rule["cap_N"]-rule["base_N"])*u**3*(10-15*u+6*u**2)
        law = plan["case"]["law"]
        expected = cap if law == "high" else np.clip(abs(requested)/np.sin(np.deg2rad(rule["preferred_angle_deg"])), rule["base_N"], cap)
        schedule_error = float(np.max(abs(command-expected)))
    actual_x = thrust[at_control] * np.sin(angle[at_control])
    period = plan["task"]["control_dt_s"]
    energy = x[:, 20]
    impulse = float(np.trapezoid(thrust[interval], time[interval]))
    first_failure = np.flatnonzero(positions > plan["acceptance"]["max_position_error_m"])
    metrics = dict(source=path.relative_to(ROOT).as_posix(), physics_dt_s=summary["physics_dt_s"],
                   passed=summary["task_passed"], position_error_m=summary["max_position_error_m"],
                   attitude_error_deg=summary["max_attitude_tracking_error_deg"],
                   energy_J=summary["electrical_energy_J"], peak_power_W=summary["peak_power_W"],
                   pitch_window_energy_J=float(np.diff(energy[interval]).sum()),
                   tail_impulse_pitch_window_Ns=impulse, mean_tail_N=impulse/(stop-start),
                   peak_tail_N=float(thrust.max()), schedule_error_N=schedule_error,
                   direction_clipped_s=period * summary["tail_direction_saturated_control_cycles"],
                   force_tracking_rms_N=float(np.sqrt(np.mean((requested-actual_x)**2))),
                   max_command_to_actual_angle_gap_deg=float(np.rad2deg(np.abs(target_angle-angle[at_control]).max())),
                   first_position_failure_s=float(time[first_failure[0]]) if len(first_failure) else None,
                   peak_actual_angle_deg=float(np.rad2deg(np.abs(angle[interval]).max())),
                   peak_pitch_window_pos_m=float(positions[interval].max()),
                   allocation_failures=summary["allocation_failures"], governed_steps=summary["power_governor_steps"],
                   driver_clipped_steps=summary["driver_clipped_steps"],
                   failed_gates=[k for k, passed in summary["checks"].items() if not passed])
    return metrics, (time, positions, thrust, np.rad2deg(angle))


def plot(data):
    fig, axes = plt.subplots(3, 2, figsize=(11.2, 8.5), sharex=True, layout="constrained")
    labels = {"base": "Fixed 2 N", "high": "High (4 N plateau)", "demand": "Demand (35 deg)",
              "demand_slow_current": "Demand, no forecast"}
    colors = {"base": "#575756", "high": "#0072B2", "demand": "#D55E00", "demand_slow_current": "#009E73"}
    styles = {"base": "--", "high": "-", "demand": "-.", "demand_slow_current": ":"}
    for col, speed in enumerate(["nominal", "slow"]):
        names = [f"base_{speed}", f"high_{speed}", f"demand_{speed}"]
        if speed == "slow":
            names.append("demand_slow_current")
        for name in names:
            metrics, (t, pos, thrust, angle) = data[name]
            key = name if name == "demand_slow_current" else name.split("_")[0]
            label = labels[key] + ("" if metrics["passed"] else " [FAIL]")
            for ax, values in zip(axes[:, col], [pos*100, thrust, angle]):
                ax.plot(t, values, label=label, color=colors[key], linestyle=styles[key], lw=1.7)
        axes[0, col].set_title(speed.capitalize() + " servo")
        axes[0, col].axhline(20, color="black", linestyle=":", linewidth=.9)
        axes[0, col].set_yscale("symlog", linthresh=5, base=10)
        axes[1, col].set_ylim(-.1, 4.25)
        axes[2, col].set_ylim(-92, 92)
        axes[1, col].legend(fontsize=8, loc="lower center", ncol=2)
        axes[2, col].set_xlabel("Simulation time (s)")
        for ax in axes[:, col]:
            ax.axvspan(2, 9, alpha=.045, color="#0072B2")
            ax.grid(alpha=.2)
    for ax, label in zip(axes[:, 0], ["Position error (cm, symlog)", "Delivered tail thrust (N)", "Actual tail angle (deg)"]):
        ax.set_ylabel(label)
    fig.suptitle("Stationary pitch, +/-10 deg | recorded 1 ms simulation trajectories\nShading marks the pitch maneuver; dotted horizontal line is the 20 cm position limit", fontsize=12)
    for ext in ["png", "pdf"]:
        fig.savefig(ROOT/f"figures/pitch_reserve.{ext}", dpi=160)
    plt.close(fig)


def main():
    plan = load_plan()
    if read(RUN/"manifest.json")["status"] != "completed":
        raise RuntimeError("Incomplete experiment")
    out = ROOT/"runs/pitch_reserve_analysis_v1"
    out.mkdir(exist_ok=False)
    old = ROOT/plan["reserve"]["source"]
    dirs = {f"base_{speed}":old/name for speed,name in plan["reserve"]["baseline_samples"].items()}
    dirs.update({s["name"]:RUN/s["name"] for s in plan["reserve"]["cases"]})
    first, selected, audits = {}, {}, {}
    inputs = {SPEC, RUN/"source_snapshot.zip", RUN/"refinement.json",
              ROOT/"src/analyze_pitch_reserve.py", ROOT/"src/analyze_stationary_pitch.py"}
    for name, stem in dirs.items():
        path = stem.with_name(stem.name + "_1ms")
        first[name] = summarize(path)
        metrics, _ = first[name]
        inputs.update(path/file for file in ["trajectory.npz", "controls.json", "case_plan.json", "summary.json"])
        candidates = [path]
        if metrics["passed"]:
            half = stem.with_name(stem.name + "_0p5ms")
            candidates.append(half)
            if not half.is_dir():
                raise RuntimeError(f"Missing refinement {half}")
            metrics, _ = summarize(half)
            inputs.update(half/file for file in ["trajectory.npz", "controls.json", "case_plan.json", "summary.json"])
        selected[name] = metrics
        if stem.parent == RUN:
            for path in candidates:
                audits[path.name] = audit(path)
                inputs.add(path/"actuators.npz")
    plot(first)
    checks = read(RUN/"refinement.json")
    # At 2 s the integrator has finished preparation and has yet to execute
    # the first pitch-mode command. Compare the entire state, including energy.
    entry_checks = {}
    entry_index = int(round(plan["pitch_study"]["pitch_window_s"][0] / .001))
    for spec in plan["reserve"]["cases"]:
        if spec["horizon_s"] != .01:
            continue
        base_name = "base_slow" if spec["slow"] else "base_nominal"
        def entry(name):
            path = ROOT / first[name][0]["source"] / "trajectory.npz"
            return np.load(path)["samples"][entry_index]
        entry_checks[spec["name"]] = float(np.max(np.abs(entry(spec["name"])-entry(base_name))))
    schedules_ok = all(r["schedule_error_N"] < 1e-10 for r in [*selected.values(), *(d[0] for d in first.values())])
    passed = schedules_ok and max(entry_checks.values()) < 1e-10 and all(a["passed"] for a in audits.values()) and all(
        v["passed"] and v["half_task_passed"] for v in checks.values() if "passed" in v)
    write(out/"results.json", dict(selected=selected, first={n:p[0] for n,p in first.items()},
        audits=audits, refinement=checks, matched_entry_max_abs=entry_checks,
        inputs={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(inputs)}, verified=passed))
    with (out/"comparison.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["case", *next(iter(selected.values())).keys()])
        writer.writeheader()
        writer.writerows(dict(case=n, **r) for n,r in selected.items())
    for name, m in selected.items():
        print(name, *(round(m[k],4) for k in ["position_error_m", "attitude_error_deg", "energy_J", "peak_power_W",
                                       "mean_tail_N", "direction_clipped_s", "force_tracking_rms_N", "peak_actual_angle_deg"]), m["passed"])
    print("audit and refinement checks:", passed)
    if not passed:
        raise ValueError("Review failed validation")


if __name__ == "__main__":
    main()
