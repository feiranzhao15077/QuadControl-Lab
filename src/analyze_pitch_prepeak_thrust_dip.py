"""Use archived physical trajectories to separate preparation, braking, and return."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from analyze_pitch_return_throttle import measure
from pitch_double_reversal import write_table
from pitch_joint_dwell_turn import JointController, ROOT, casepath, pitch, read, samples, write
from pitch_prepeak_thrust_dip import SPEC, thrust_reduction
from pitch_return_pulse import digest


def frozen_effect(state, plan, controls, law, peak_s, dt):
    """Difference at the original peak if hinge, attitude and world-z trim are held."""
    plant = pitch.VectorPlant(plan, "C", False)
    i, j = round(law["window_s"][0] / dt), round(peak_s / dt)
    period = round(plan["task"]["control_dt_s"] / dt)
    trace = state[i:j+1]
    decay = np.exp(-dt / plant.taus[4])
    delta = np.zeros(len(trace))
    for n in range(len(trace)-1):
        row = controls[(i+n) // period]
        thrust = row["tail_target_N"]
        reduction = thrust_reduction(row["time_s"], law)
        driver_change = (np.sqrt(thrust - reduction) - np.sqrt(thrust)) / np.sqrt(plant.kt[4])
        delta[n+1] = decay * delta[n] + (1-decay) * driver_change
    delta_tail = plant.kt[4] * delta * (2 * trace[:, 18] + delta)
    body_fx = delta_tail * np.sin(trace[:, 19])
    rot = Rotation.from_quat(trace[:, [8, 9, 10, 7]]).as_matrix()
    # Remove body-z force using the world-z balance for both allocations.
    projection = rot[:, 0, 0] - rot[:, 0, 2] * rot[:, 2, 0] / rot[:, 2, 2]
    t = trace[:, 0]
    delta_a = body_fx * projection / plant.mass
    return dict(reference_peak_s=peak_s, motor_lag_s=plant.taus[4],
                frozen_impulse_body_x_Ns=float(np.trapezoid(body_fx, t)),
                frozen_delta_x_at_reference_peak_m=float(np.trapezoid((peak_s-t) * delta_a, t)))


def early_data(path, speed, dt, kind, spec):
    plan = read(path / "controller_plan.json")
    law = spec["law"]
    return_law = {"law": plan["return_throttle"]}
    # Reuse the same original endpoint definitions, gate measurements and return audit.
    row, _ = measure(path, speed, dt, kind, return_law)
    row["first_return_cut_s"] = row.pop("first_thrust_cut_s")
    state = samples(path)
    t = state[:, 0]
    prep = state[t <= 7.0 + 1e-10]
    idx = np.argmin(prep[:, 1])
    row.update(pre_7_min_x_m=prep[idx, 1], pre_7_min_x_s=prep[idx, 0])
    model = pitch.VectorPlant(plan, "C", False)
    orig = JointController(model)
    controls = read(path / "controls.json")
    ticks = []
    for c in controls:
        time = c["time_s"]
        if time < law["window_s"][0] - 1e-10 or time >= 7.70-1e-10:
            continue
        s = state[round(time / dt), 1:]
        thrust = model.kt[4] * s[17]**2
        fx = thrust * np.sin(s[18])
        raw = c["requested_tail_x_N"]
        if time < 7.0:
            base = orig.pitch_tail_thrust(time, raw)
            cut = thrust_reduction(time, law) if kind == "candidate" else 0.
            np.testing.assert_allclose(c["tail_target_N"], base-cut, atol=1e-12, rtol=0.)
            direction, _ = orig.pitch_tail_direction_request(time, s, raw, base)
            limit = np.sin(np.deg2rad(model.servo["command_limit_deg"]))
            angle = np.arcsin(np.clip(direction/base, -limit, limit))
            np.testing.assert_allclose(c["desired_angle_rad"], angle, atol=1e-12, rtol=0.)
        ticks.append(dict(speed=speed, dt_s=dt, kind=kind, time_s=time, x_m=s[0], vx_mps=s[3],
                          commanded_thrust_N=c["tail_target_N"], actual_thrust_N=thrust,
                          actual_angle_deg=np.rad2deg(s[18]), raw_body_Fx_N=raw, actual_body_Fx_N=fx,
                          actual_minus_raw_N=fx-raw))
    intervals = []
    bounds = [*law["window_s"], 6.60, 7.00, 7.51, 7.69]
    for start, end in zip(bounds, bounds[1:]):
        part = [c for c in ticks if start-1e-10 <= c["time_s"] < end-1e-10]
        if round(end/dt) >= len(state) or not part:
            continue
        delta_v = state[round(end/dt), 4] - state[round(start/dt), 4]
        intervals.append(dict(speed=speed, dt_s=dt, kind=kind, start_s=start, end_s=end, ticks=len(part),
                              actual_minus_raw_body_impulse_Ns=sum(c["actual_minus_raw_N"] for c in part)*plan["task"]["control_dt_s"],
                              actual_world_delta_vx_mps=delta_v))
    return row, ticks, intervals, state


def plot(out, spec, paths, ticks):
    fig, axes = plt.subplots(2, 2, figsize=(10.8, 6.6), layout="constrained")
    dt = spec["steps_s"][0]
    for speed, ax, title in zip(spec["speeds"], axes[0], ("名义舵机", "舵机慢 15%"), strict=True):
        for bound in [-20, 20]:
            ax.axhline(bound, color="#555", ls=":", lw=.8)
        ax.set(title=title, ylabel="前后位置（cm）", xlim=(0, 12))
        for kind, label, color, style in (("baseline", "仅回程降推力", "#924C21", "--"),
                                         ("candidate", "加一次前段降推力", "#006CA4", "-")):
            state = samples(paths[speed, kind])
            ax.plot(state[:, 0], state[:, 1]*100, c=color, ls=style, label=label, lw=1.6)
            if speed != "slow15":
                continue
            rows = [r for r in ticks if r["speed"] == speed and r["dt_s"] == dt and r["kind"] == kind]
            time = [r["time_s"] for r in rows]
            axes[1, 0].plot(time, [r["actual_thrust_N"] for r in rows], c=color, ls=style, lw=1.65, label=label)
            axes[1, 1].plot(time, [100*r["vx_mps"] for r in rows], c=color, ls=style, lw=1.65)
            if kind == "candidate":
                axes[1, 0].step(time, [r["commanded_thrust_N"] for r in rows], where="post", c="#72488C",
                                ls=":", lw=1.25, label="新推力指令")
    axes[0, 0].legend(frameon=False, fontsize=9)
    axes[1, 0].set(title="慢速组尾桨总推力", ylabel="推力（N）", xlim=(6.1, 7.15))
    axes[1, 0].legend(frameon=False, fontsize=8)
    axes[1, 1].set(title="慢速组前后速度", ylabel="向前为正（cm/s）", xlim=(6.1, 7.69))
    for ax in axes.flat:
        ax.axvspan(*spec["law"]["window_s"], color="#36856E", lw=0, alpha=.12)
        ax.set_xlabel("仿真时间（s）")
        ax.grid(axis="y", alpha=.18)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("第二次换向前段短暂降低尾推力 · 1 ms 实算轨迹")
    fig.savefig(ROOT / "figures" / (out.name + ".png"), dpi=175)
    plt.close(fig)


def main():
    spec = read(SPEC)
    ref = ROOT / spec["reference_run"]
    out = ROOT / "runs" / spec["study_id"]
    manifest = read(out / "manifest.json")
    if manifest["status"] not in ("integrations_finished", "completed") or read(out / "plan.json")["experiment"] != spec:
        raise ValueError("Incomplete batch or different protocol")
    rows, ticks, intervals, contrasts, estimates = [], [], [], [], []
    paths, refinement = {}, {}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            pair, states = {}, {}
            for kind, root in (("baseline", ref), ("candidate", out)):
                path = casepath(root/speed, dt)
                row, history, segments, state = early_data(path, speed, dt, kind, spec)
                rows.append(row)
                ticks.extend(history)
                intervals.extend(segments)
                pair[kind], states[kind] = row, state
                if dt == spec["steps_s"][0]:
                    paths[speed, kind] = path
            a, b = pair["baseline"], pair["candidate"]
            old, new = states["baseline"], states["candidate"]
            old_path = ROOT / a["source"]
            plan = read(old_path / "controller_plan.json")
            cut_s = spec["law"]["window_s"][0] + plan["task"]["control_dt_s"]
            cut = round(cut_s/dt)+1
            if not np.array_equal(old[:cut], new[:cut]):
                raise ValueError("Paired states differ before the first new command")
            peak_s = a["post_turn_max_x_time_s"]
            forecast = frozen_effect(old, plan, read(old_path/"controls.json"), spec["law"], peak_s, dt)
            peak = round(peak_s/dt)
            own_complete = bool(b["completed"] and b["subsequent_min_x_m"] is not None)
            forecasts_actual = new[peak, 1] - old[peak, 1] if peak < len(new) else None
            estimates.append(dict(speed=speed, dt_s=dt, actual_delta_x_at_reference_peak_m=forecasts_actual, **forecast))
            delta = dict(speed=speed, dt_s=dt, identical_prefix_s=cut_s)
            for key in ("post_turn_max_x_m", "subsequent_min_x_m", "pre_7_min_x_m", "full_peak_m", "peak_power_W", "electrical_energy_J"):
                delta["change_"+key] = b[key]-a[key] if own_complete else None
            cap = plan["acceptance"]["max_position_error_m"]
            delta["partial_shape_met"] = bool(own_complete and b["post_turn_max_x_m"] < a["post_turn_max_x_m"]
                and b["full_peak_m"] < a["full_peak_m"] and min(b["subsequent_min_x_m"], b["pre_7_min_x_m"]) >= -cap)
            contrasts.append(delta)
        full, half = [casepath(out/speed, dt) for dt in spec["steps_s"]]
        check = pitch.compare_steps(read(full/"case_plan.json"), full, half)
        check["same_gates"] = read(full/"summary.json")["checks"] == read(half/"summary.json")["checks"]
        refinement[speed] = check
    for filename, data in (("comparison", rows), ("paired_effects", contrasts), ("early_ticks", ticks),
                           ("force_and_speed_intervals", intervals), ("frozen_estimates", estimates)):
        write_table(out/(filename+".csv"), data)
    write(out/"refinement.json", refinement)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(out, spec, paths, ticks)
    candidates = [r for r in rows if r["kind"] == "candidate"]
    kept = all(v for r in candidates for k,v in r.items()
               if k.startswith("gate_") and (r["speed"] == "nominal" or k != "gate_path"))
    manifest.update(status="completed", full_acceptance=all(r["task_passed"] for r in candidates),
                    partial_criterion_met=kept and all(r["partial_shape_met"] for r in contrasts if r["speed"]=="slow15"),
                    refinement_consistent=all(r["passed"] and r["same_gates"] for r in refinement.values()),
                    analysis_sha256=digest(Path(__file__)))
    write(out/"manifest.json", manifest)


if __name__ == "__main__":
    main()
