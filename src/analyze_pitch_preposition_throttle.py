"""Pair saved flights, verify identical pre-intervention states, and plot measured paths."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import write_table
from pitch_joint_dwell_turn import samples
from pitch_preposition_throttle import ROOT, SPEC, casepath, digest, pitch, read, write
from pitch_two_knot_additivity import crossing
from pitch_two_knot_amplitude_pair import excursion


def measure(path, spec, speed, dt, kind):
    state = samples(path)
    t, x = state[:, 0], state[:, 1]
    log = read(path / "controls.json")
    summary = read(path / "summary.json")
    plan = read(path / "case_plan.json")
    plant = pitch.VectorPlant(plan, "C", False)
    target = spec["law"]["target_deg"]
    onset = spec["law"]["transition_times_s"][0]
    entry, end = spec["assessment_window_s"]
    radial = np.linalg.norm(state[:, 1:4] - state[0, 1:4], axis=1)
    assert np.isclose(radial.max(), summary["max_position_error_m"], atol=1e-12, rtol=0)
    details = dict(kind=kind, speed=speed, dt_s=dt, case=path.relative_to(ROOT).as_posix(),
                   duration_s=t[-1], first_3d_crossing_s=crossing(t, radial, plan["acceptance"]["max_position_error_m"]),
                   full_peak_s=t[radial.argmax()], min_x_m=x.min(), min_x_s=t[x.argmin()],
                   max_x_m=x.max(), max_x_s=t[x.argmax()], **excursion(state, spec["endpoints_from_s"]))
    for field in ("completed", "task_passed", "abort_reason", "max_position_error_m", "max_altitude_error_m",
                  "max_attitude_tracking_error_deg", "peak_tilt_deg", "peak_power_W", "electrical_energy_J",
                  "final_position_error_m", "final_speed_mps", "final_tilt_deg", "final_rate_radps"):
        details[field] = summary[field]
    details.update({f"gate_{key}": value for key, value in summary["checks"].items()})
    angle = np.rad2deg(state[:, 19])
    actual_thrust = plant.kt[4] * state[:, 18]**2
    actual_fx = actual_thrust * np.sin(state[:, 19])
    entry_idx = round(entry / dt)
    details["entry_angle_deg"] = angle[entry_idx] if entry_idx < len(t) else None
    details["entry_gap_deg"] = abs(angle[entry_idx] - target) if entry_idx < len(t) else None
    hits = np.flatnonzero((t >= onset) & (t <= end) & (abs(angle - target) <= spec["entry_tolerance_deg"]))
    details["first_within_tolerance_s"] = t[hits[0]] if hits.size else None
    ticks = []
    for tick in log:
        time = tick["time_s"]
        if onset - 1e-10 <= time <= spec["law"]["transition_times_s"][-1] + 1e-10:
            i = round(time / dt)
            ticks.append(dict(kind=kind, speed=speed, dt_s=dt, time_s=time, x_m=x[i], vx_mps=state[i, 4],
                              actual_angle_deg=angle[i], command_deg=np.rad2deg(tick["desired_angle_rad"]),
                              raw_Fx_N=tick["requested_tail_x_N"], actual_Fx_N=actual_fx[i],
                              target_thrust_N=tick["tail_target_N"], actual_thrust_N=actual_thrust[i]))
    dt_control = plan["task"]["control_dt_s"]
    before = [r for r in ticks if r["time_s"] < entry - 1e-10]
    details["preparation_Fx_error_impulse_Ns"] = dt_control * sum(r["actual_Fx_N"] - r["raw_Fx_N"] for r in before)
    return details, ticks


def plot(out, paths, ticks, spec):
    fig, axes = plt.subplots(2, 2, figsize=(10.1, 6.8), layout="constrained")
    start, _, end_hold, release = spec["law"]["transition_times_s"]
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        ax.set(title=title, xlabel="仿真时间（s）", ylabel="前后位置（m，向前为正）")
        for y in (-.2, .2):
            ax.axhline(y, lw=.8, ls=":", color="#525252")
    for kind, color, style, name in (("baseline", "#8B4F20", "--", "原控制"), ("candidate", "#006BA4", "-", "预转并调推力")):
        for speed, ax in zip(spec["speeds"], axes[0], strict=True):
            state = samples(paths[speed, kind])
            ax.plot(state[:, 0], state[:, 1], color=color, ls=style, lw=1.6, label=name)
        rows = [r for r in ticks if r["speed"] == "slow15" and r["dt_s"] == spec["steps_s"][0] and r["kind"] == kind]
        time = [r["time_s"] for r in rows]
        for ax, field in zip(axes[1], ("actual_angle_deg", "actual_thrust_N"), strict=True):
            ax.plot(time, [r[field] for r in rows], color=color, ls=style, lw=1.7, label=name)
        if kind == "candidate":
            for ax, field in zip(axes[1], ("command_deg", "target_thrust_N"), strict=True):
                ax.step(time, [r[field] for r in rows], where="post", color="#67407B", ls=":", lw=1.2, label="新方案指令")
    axes[0, 0].legend(frameon=False)
    axes[1, 0].legend(frameon=False, fontsize=8)
    for ax, title, unit in zip(axes[1], ("慢速组尾桨角度", "慢速组尾桨总推力"), ("向后为负（°）", "推力（N）"), strict=True):
        ax.set(title=title, xlabel="仿真时间（s）", ylabel=unit, xlim=(start, release))
        ax.axvline(spec["assessment_window_s"][0], color="#666", lw=.85, ls="--")
        ax.axvline(end_hold, color="#666", lw=.8, ls=":")
    for ax in axes[0]:
        ax.axvspan(start, release, alpha=.08, color="#176077")
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.18)
    fig.suptitle("固定 20 cm 尾杆 · 提前转向与推力调节 · 1 ms 实际轨迹")
    fig.savefig(ROOT / "figures" / (out.name + ".png"), dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    base = ROOT / spec["reference_run"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed") or read(out / "plan.json")["experiment"] != spec:
        raise ValueError("Simulation batch or archived protocol incomplete")
    metrics, ticks, pairs, refinement, paths = [], [], [], {}, {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            by_kind = {}
            ref, candidate = [casepath(p / speed, dt) for p in (base, out)]
            cut = round(spec["law"]["transition_times_s"][0] / dt) + 1
            assert np.array_equal(samples(ref)[:cut], samples(candidate)[:cut])
            for kind, path in (("baseline", ref), ("candidate", candidate)):
                row, history = measure(path, spec, speed, dt, kind)
                by_kind[kind] = row
                metrics.append(row)
                ticks.extend(history)
                if dt == spec["steps_s"][0]:
                    paths[speed, kind] = path
            old, new = by_kind["baseline"], by_kind["candidate"]
            complete = old["completed"] and new["completed"]
            matched = complete and all(r["subsequent_min_x_m"] is not None for r in (old, new))
            change = dict(speed=speed, dt_s=dt, identical_preparation_entry=True)
            for key in ("max_position_error_m", "min_x_m", "post_turn_max_x_m", "subsequent_min_x_m", "peak_power_W", "electrical_energy_J"):
                change["delta_" + key] = new[key] - old[key] if complete and None not in (old[key], new[key]) else None
            change["directional_and_3d_benefit"] = bool(matched and new["max_position_error_m"] < old["max_position_error_m"]
                and max(0., new["post_turn_max_x_m"]) <= max(0., old["post_turn_max_x_m"])
                and max(0., -new["subsequent_min_x_m"]) <= max(0., -old["subsequent_min_x_m"]))
            pairs.append(change)
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        check = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        check["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinement[speed] = check
    write_table(out / "comparison.csv", metrics)
    write_table(out / "paired_effects.csv", pairs)
    write_table(out / "intervention_ticks.csv", ticks)
    write(out / "refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(out, paths, ticks, spec)
    manifest.update(status="completed", analysis_sha256=digest(Path(__file__)),
                    refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinement.values()),
                    slow_entry_within_tolerance=all(r["entry_gap_deg"] is not None and r["entry_gap_deg"] <= spec["entry_tolerance_deg"]
                        for r in metrics if r["kind"] == "candidate" and r["speed"] == "slow15"),
                    benefit_with_nominal_gates_retained=all(p["directional_and_3d_benefit"] for p in pairs if p["speed"] == "slow15")
                    and all(r["task_passed"] for r in metrics if r["kind"] == "candidate" and r["speed"] == "nominal"))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
