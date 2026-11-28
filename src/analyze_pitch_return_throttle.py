"""Measure the post-peak intervention from saved physical states and control ticks."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from analyze_pitch_return_pulse import effect
from pitch_double_reversal import write_table
from pitch_joint_dwell_turn import JointController, ROOT, casepath, pitch, read, samples, write
from pitch_return_pulse import digest
from pitch_return_throttle import SPEC
from pitch_two_knot_additivity import crossing
from pitch_two_knot_amplitude_pair import excursion


def measure(path, speed, dt, kind, spec):
    state = samples(path)
    t = state[:, 0]
    summary = read(path / "summary.json")
    ctrl = read(path / "controller_plan.json")
    model = pitch.VectorPlant(ctrl, "C", False)
    baseline = JointController(model)
    law = spec["law"]
    start, stop = law["eligible_s"]
    cap = ctrl["acceptance"]["max_position_error_m"]
    distance = np.linalg.norm(state[:, 1:4] - state[0, 1:4], axis=1)
    np.testing.assert_allclose(distance.max(), summary["max_position_error_m"], atol=1e-12, rtol=0)
    row = dict(kind=kind, speed=speed, dt_s=dt, source=path.relative_to(ROOT).as_posix(),
               full_peak_m=distance.max(), full_peak_s=t[distance.argmax()], first_cross_s=crossing(t, distance, cap),
               **excursion(state, start))
    for key in ("completed", "duration_s", "task_passed", "abort_reason", "max_altitude_error_m",
                "max_attitude_tracking_error_deg", "peak_tilt_deg", "peak_power_W", "electrical_energy_J",
                "final_position_error_m", "final_speed_mps", "final_tilt_deg", "final_rate_radps"):
        row[key] = summary[key]
    row.update({f"gate_{k}": v for k, v in summary["checks"].items()})
    ticks = []
    trigger, first_change, max_angle_diff = None, None, 0.
    for record in read(path / "controls.json"):
        time = record["time_s"]
        if not start <= time < stop or record["mode"] != "prescribed_pitch":
            continue
        x = state[round(time / dt), 1:]
        force = record["requested_tail_x_N"]
        thrust = model.kt[4] * x[17]**2
        actual_fx = thrust * np.sin(x[18])
        base = baseline.pitch_tail_thrust(time, force)
        base_dir, _ = baseline.pitch_tail_direction_request(time, x, force, base)
        limit = np.sin(np.deg2rad(model.servo["command_limit_deg"]))
        expected_angle = np.arcsin(np.clip(base_dir / base, -limit, limit))
        max_angle_diff = max(max_angle_diff, abs(np.rad2deg(record["desired_angle_rad"] - expected_angle)))
        target = record["tail_target_N"]
        if record.get("throttle_trigger_s") is not None:
            trigger = record["throttle_trigger_s"]
        if first_change is None and target < base - 1e-10:
            first_change = time
        ticks.append(dict(kind=kind, speed=speed, dt_s=dt, time_s=time, raw_Fx_N=force, actual_Fx_N=actual_fx,
                          actual_thrust_N=thrust, target_N=target, baseline_schedule_N=base,
                          actual_angle_deg=np.rad2deg(x[18]), command_angle_deg=np.rad2deg(record["desired_angle_rad"])))
    assert max_angle_diff < 1e-9
    evaluation = [z for z in ticks if 7.7 - 1e-10 <= z["time_s"] < 8.7 - 1e-10]
    errors = np.array([z["actual_Fx_N"] - z["raw_Fx_N"] for z in evaluation])
    row.update(trigger_s=trigger, first_thrust_cut_s=first_change, max_same_state_direction_error_deg=max_angle_diff,
               min_commanded_thrust_return_N=min((z["target_N"] for z in ticks), default=None),
               force_rms_7p7_8p7_N=float(np.sqrt(np.mean(errors**2))) if len(errors) else None,
               excess_aft_impulse_7p7_8p7_Ns=float(np.maximum(-errors, 0).sum() * ctrl["task"]["control_dt_s"]),
               force_window_ticks=len(evaluation))
    return row, ticks


def plot(out, spec, history, by_case):
    fig, axes = plt.subplots(2, 2, figsize=(10.8, 6.6), layout="constrained")
    dt = spec["steps_s"][0]
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        ax.set(title=title, ylabel="前后位置（cm）", xlim=(0, 12))
        for y in (-20, 20):
            ax.axhline(y, color="#666", lw=.8, ls=":")
        for kind, color, style, label in (("baseline", "#9C5122", "--", "原控制"), ("candidate", "#006BA4", "-", "回程降推力")):
            row = by_case[speed, dt, kind]
            states = samples(ROOT / row["source"])
            ax.plot(states[:, 0], states[:, 1] * 100, c=color, ls=style, lw=1.65, label=label)
            if speed != "slow15":
                continue
            data = [r for r in history if r["dt_s"] == dt and r["speed"] == speed and r["kind"] == kind]
            t = [r["time_s"] for r in data]
            axes[1, 0].plot(t, [r["actual_thrust_N"] for r in data], c=color, ls=style, lw=1.7, label=label)
            axes[1, 1].plot(t, [r["actual_Fx_N"] - r["raw_Fx_N"] for r in data], c=color, ls=style, lw=1.7)
            if kind == "candidate":
                axes[1, 0].step(t, [r["target_N"] for r in data], where="post", lw=1, ls=":", color="#653F81", label="新推力指令")
                if row["trigger_s"] is not None:
                    for panel in axes[1]:
                        panel.axvline(row["trigger_s"], c="#777", ls=":", lw=.9)
    axes[0, 0].legend(frameon=False)
    axes[1, 0].legend(frameon=False, fontsize=8)
    axes[1, 0].set(title="慢速组尾桨总推力", ylabel="推力（N）")
    axes[1, 1].set(title="慢速组前后力偏差", ylabel="实际前后力减当前请求（N）")
    axes[1, 1].axhline(0, lw=.8, color="#666")
    for ax in axes.flat:
        ax.set_xlabel("仿真时间（s）")
        ax.grid(axis="y", alpha=.18)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("前冲转为回程后减小向后推力 · 1 ms 实际轨迹")
    fig.savefig(ROOT / "figures" / (out.name + ".png"), dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    ref = ROOT / spec["reference_run"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed") or read(out / "plan.json")["experiment"] != spec:
        raise ValueError("Conditions or integration status differ")
    rows, effects, history, by_case, refinements = [], [], [], {}, {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            for kind, root in (("baseline", ref), ("candidate", out)):
                row, ticks = measure(casepath(root / speed, dt), speed, dt, kind, spec)
                rows.append(row)
                history.extend(ticks)
                by_case[speed, dt, kind] = row
            a, b = [by_case[speed, dt, kind] for kind in ("baseline", "candidate")]
            pair = effect(a, b)
            pair["candidate"] = pair.pop("pulse")
            old, new = [samples(ROOT / r["source"]) for r in (a, b)]
            end = min(len(new), len(old))
            if b["first_thrust_cut_s"] is not None:
                end = round(b["first_thrust_cut_s"] / dt) + 1
            if not np.array_equal(old[:end], new[:end]):
                raise ValueError("Pre-intervention states differ from paired reference")
            pair["identical_prefix_through_s"] = old[end-1, 0]
            effects.append(pair)
        full, half = [casepath(out / speed, dt) for dt in spec["steps_s"]]
        result = pitch.compare_steps(read(full / "case_plan.json"), full, half)
        result["same_gates"] = read(full / "summary.json")["checks"] == read(half / "summary.json")["checks"]
        refinements[speed] = result
    write_table(out / "comparison.csv", rows)
    write_table(out / "paired_effects.csv", effects)
    write_table(out / "return_ticks.csv", history)
    write(out / "refinement.json", refinements)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(out, spec, history, by_case)
    slow = [p for p in effects if p["speed"] == "slow15"]
    kept_gates = all(v for r in rows if r["kind"] == "candidate" for k,v in r.items()
                     if k.startswith("gate_") and (r["speed"] == "nominal" or k != "gate_path"))
    manifest.update(status="completed", refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinements.values()),
                    local_criterion_met=bool(kept_gates and all(p["directional_criterion_met"] and
                        p["full_peak_reduction_m"] > 0 for p in slow)), analysis_sha256=digest(Path(__file__)))
    write(out / "manifest.json", manifest)


if __name__ == "__main__":
    main()
