"""Audit and plot archived predictions and real Python traces, without rerunning flights."""
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_passive import differences, read_json, samples, write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/dynamic_allocation_v1"
OUT = ROOT / "runs/dynamic_allocation_analysis_v1"
OLD = ROOT / "runs/response_momentum_power_v2"
OLD_B200 = ROOT / "runs/low_power_mass_ablation_v1"


def analyze_case(folder, s):
    a, _ = samples(folder / "physics.npz")
    e, _ = samples(folder / "actuator_physics.npz")
    t, _ = samples(folder / "tail_physics.npz")
    cfg = read_json(folder / "conditions.json")
    p, dt = cfg["physical"], cfg["physics_dt_s"]
    records = [json.loads(line) for line in (folder / "allocation.jsonl").read_text().splitlines()]
    with (folder / "control.csv").open(encoding="utf-8") as f:
        control = list(csv.DictReader(f))
    motor_error, power_error, wrench_error = [], [], []
    actual_torque = a[:, 23:26] + t[:, 7:10] + e[:, 27:30]
    actual_wrench = np.column_stack([t[:, 4:6], a[:, 22] + t[:, 6], actual_torque])
    for r in records:
        start = round(r["time_s"] / dt)
        count = min(len(r["predicted_speeds_radps"]), len(e) - start)
        if not count:
            continue
        motor_error.append(float(np.max(np.abs(
            np.array(r["predicted_speeds_radps"][:count]) - e[start:start+count, 11:16]))))
        power_error.append(float(np.max(np.abs(
            np.array(r["predicted_power_W"][:count]) - e[start:start+count, 16:21].sum(axis=1)))))
        if count == len(r["predicted_speeds_radps"]):
            wrench_error.append(actual_wrench[start:start+count].mean(axis=0)
                                - np.array(r["predicted_wrench"]))
    wrench_error = np.array(wrench_error)
    control_times = np.array([float(r["time_s"]) for r in control])
    indices = np.searchsorted(control_times, a[:, 0] + 1e-10, side="right") - 1
    requested = np.array([[float(r[f"torque_requested_{j}_Nm"]) for j in range(3)] for r in control])
    mask = (a[:, 0] >= 2.5) & (a[:, 0] < 3.95)
    torque_rms = float(np.sqrt(np.mean(np.sum((actual_torque[mask] - requested[indices[mask]])**2, axis=1))))
    # Recompute energy from archived per-motor input; physical energy ledger was
    # independently checked last increment and prediction equality is checked here.
    power = e[:, 16:21].sum(axis=1)
    checks = dict(
        finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
        clocks=bool(np.array_equal(a[:, 0], e[:, 0]) and np.allclose(np.diff(a[:, 0]), dt, atol=1e-10)),
        energy_integral=bool(np.allclose(np.cumsum(power)*dt, e[:, -1], atol=1e-7, rtol=0)),
        power_limit=bool(power.max() <= p["power_cap_W"] + 1e-6),
        nonnegative_speeds=bool(e[:, 11:16].min() >= 0),
        main_driver_cap=bool(max(float(r["main_collective_command_N"]) for r in control) <= 20 + 1e-6),
        selected_prediction_feasible=all(r["selected_constraint_min"] >= -1e-8 for r in records),
        predicted_motor_matches_applied=max(motor_error) < 1e-6,
        predicted_power_matches_applied=max(power_error) < 1e-5,
        no_unmodelled_power_backstop=bool(s["power_limited_steps"] == 0),
    )
    row = dict(
        id=s["id"], vehicle=s["vehicle"], passed=s["passed"],
        failed_checks=[k for k, v in s["checks"].items() if not v],
        height_loss_m=s["max_altitude_loss_m"], inverted_error_deg=s["inversion_max_error_deg"],
        inverted_rate_radps=s["inversion_max_rate_radps"],
        final_position_m=s["final_window_max"]["position_error_m"],
        final_speed_mps=s["final_window_max"]["speed_mps"],
        model_electric_J=s["model_electric_energy_J"], peak_electric_W=s["peak_model_electric_W"],
        power_limited_steps=s["power_limited_steps"], solver_fallbacks=sum(not r["accepted"] for r in records),
        solver_calls=len(records), max_solver_iterations=max(r["iterations"] for r in records),
        mean_solver_iterations=float(np.mean([r["iterations"] for r in records])),
        maneuver_torque_vector_rms_error_Nm=torque_rms,
        frozen_rate_torque_prediction_max_error_Nm=float(np.linalg.norm(wrench_error[:, 3:], axis=1).max()),
    )
    audit = dict(id=s["id"], checks=checks, max_motor_prediction_error_radps=max(motor_error),
                 max_power_prediction_error_W=max(power_error),
                 solver_statuses=dict(Counter(str(r["solver_status"]) for r in records)))
    return row, audit


def main():
    assert read_json(DATA / "manifest.json")["status"] == "completed"
    OUT.mkdir(exist_ok=False)
    rows, audits = [], []
    for s in read_json(DATA / "summary.json"):
        row, audit = analyze_case(DATA / s["id"], s)
        rows.append(row)
        audits.append(audit)
    protocol = read_json(DATA / "protocol.json")
    steps = []
    for name in ["C_dynamic_P200", "C_dynamic_highJ_P300"]:
        d = differences(DATA / name / "physics.npz", DATA / (name+"_dt_half") / "physics.npz")
        d["id"] = name
        d["passed"] = all(d[k] <= protocol["validation"][v] for k, v in [
            ("max_position_difference_m", "dt_position_m"),
            ("max_attitude_difference_deg", "dt_attitude_deg"),
            ("max_body_rate_difference_radps", "dt_rate_radps")])
        steps.append(d)
    validation = dict(trace_audits=audits, all_trace_audits_passed=all(all(a["checks"].values()) for a in audits),
                      step_checks=steps, all_step_checks_passed=all(d["passed"] for d in steps))
    write_json(OUT / "validation.json", validation)
    write_json(OUT / "summary.json", rows)
    with (OUT / "summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    compare = []
    for r in rows:
        if "dt_half" in r["id"]:
            continue
        oldname = r["id"].replace("dynamic_highJ", "highJ").replace("dynamic", "full")
        dataset = OLD_B200 if oldname == "B_full_P200" else OLD
        old = read_json(dataset / oldname / "summary.json")
        compare.append(dict(vehicle=r["vehicle"], id=r["id"], old_id=oldname,
                            old_passed=old["passed"], new_passed=r["passed"],
                            old_height_loss_m=old["max_altitude_loss_m"], new_height_loss_m=r["height_loss_m"],
                            old_inverted_rate=old["inversion_max_rate_radps"], new_inverted_rate=r["inverted_rate_radps"],
                            old_energy_J=old["model_electric_energy_J"], new_energy_J=r["model_electric_J"]))
    write_json(OUT / "comparison.json", compare)
    with plt.rc_context({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}):
        fig, axs = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
        for cap, ax in zip([300, 200], axs[0]):
            for v, color, ls in [("A", "#555555", ":"), ("B", "#A33D00", "--"), ("C", "#0072B2", "-")]:
                a, _ = samples(DATA / f"{v}_dynamic_P{cap}/physics.npz")
                ax.plot(a[:, 0], a[:, 3], color=color, ls=ls, label=f"{v} predictive")
            ax.axhline(3, color="#777777", ls="-.", label="5 m loss threshold")
            ax.set(title=f"{cap} W budget: actual simulated altitude", ylabel="Altitude (m)")
        for folder, label, color, ls in [
            (OLD / "C_highJ_P300", "C previous / high J", "#A33D00", "--"),
            (DATA / "C_dynamic_highJ_P300", "C predictive / high J", "#0072B2", "-"),
            (DATA / "A_dynamic_highJ_P300", "A predictive / high J", "#555555", ":")]:
            a, _ = samples(folder / "physics.npz")
            mask = (a[:, 0] >= 3.15) & (a[:, 0] < 3.3)
            axs[1, 0].plot(a[mask, 0], np.linalg.norm(a[mask, 11:14], axis=1), label=label, color=color, ls=ls)
        axs[1, 0].axhline(1, color="#777777", ls="-.", label="Inverted rate limit")
        axs[1, 0].set(title="300 W, high J: inverted dwell", ylabel="Body angular speed (rad/s)")
        for v, color, ls in [("A", "#555555", ":"), ("C", "#0072B2", "-")]:
            e, _ = samples(DATA / f"{v}_dynamic_P200/actuator_physics.npz")
            axs[1, 1].plot(e[:, 0], e[:, 16:21].sum(axis=1), label=f"{v} predictive / 200 W", color=color, ls=ls)
        axs[1, 1].axhline(200, color="#777777", ls="-.", label="Shared power limit")
        axs[1, 1].set(title="200 W: actual model electrical input", ylabel="Model power (W)")
        for ax in axs.flat:
            ax.set_xlabel("Python simulation time (s)")
            ax.grid(alpha=.2)
            ax.legend(fontsize=8)
        fig.suptitle("One-interval predictive allocation: fixed-tail, simulation-only comparison")
        fig.savefig(ROOT / "figures/dynamic_allocation.png", dpi=170)
        plt.close(fig)
    write_json(OUT / "field_semantics.json", dict(
        inherited="See response_momentum_power_analysis_v1/field_semantics.json for physics, aero and momentum logs",
        allocation="allocation.jsonl includes every solver status, selected driver, full interval prediction and requested wrench",
        achieved_wrench="PredictiveAllocation only: predicted interval-average aero+momentum wrench with frozen current body rate",
        alpha="1 is unused interface compatibility, not realized torque fraction; predictive integral gate uses explicit residual",
        limitations="No future reference/vehicle-state prediction; unchanged position antiwindup; local optimizer; unknown hardware inputs"))
    files = [f for f in DATA.rglob("*") if f.is_file()] + [Path(__file__)]
    write_json(OUT / "provenance.json", {str(f.relative_to(ROOT)): hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    print(json.dumps(dict(rows=rows, steps=steps, all_trace_audits_passed=validation["all_trace_audits_passed"]), indent=2))


if __name__ == "__main__":
    main()
