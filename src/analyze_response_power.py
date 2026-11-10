"""Audit saved state/actuator/power data; no whole-flight reruns."""

import csv
import hashlib
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_passive import differences, read_json, samples, write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/response_momentum_power_v2"
EXTRA = ROOT / "runs/low_power_mass_ablation_v1"
OUT = ROOT / "runs/response_momentum_power_analysis_v1"
sys.path.insert(0, str(ROOT / "quadcontrol_worktree"))
from core.dynamics import state_derivative
from core.params import ParamLoader
from core.state import QuadState
from experiments.tail_auxiliary.passive_comparison import (
    ShiftedFourRotorMixer,
    mass_variant,
)
from simulation.integrator import RungeKutta4Integrator


def main():
    assert read_json(DATA / "manifest.json")["status"] == "completed"
    OUT.mkdir(exist_ok=False)
    protocol = read_json(DATA / "protocol.json")
    base = ParamLoader().load(ROOT / "quadcontrol_worktree/configs/quad_params.yaml")
    integrator = RungeKutta4Integrator()
    rows = []
    audits = []
    assert read_json(EXTRA / "manifest.json")["status"] == "completed"
    for dataset, s in [
        (dataset, s)
        for dataset in [DATA, EXTRA]
        for s in read_json(dataset / "summary.json")
    ]:
        folder = dataset / s["id"]
        cfg = read_json(folder / "conditions.json")
        p = cfg["physical"]
        dt = cfg["physics_dt_s"]
        a, ac = samples(folder / "physics.npz")
        t, tc = samples(folder / "tail_physics.npz")
        e, ec = samples(folder / "actuator_physics.npz")
        if cfg["vehicle"] == "A":
            params, cg = base, np.zeros(3)
        else:
            params, cg, _ = mass_variant(
                base, protocol["mass_assumptions"], "ground_locked", "nominal", 0.2
            )
        initial = np.sqrt(
            ShiftedFourRotorMixer(params, cg).inverse
            @ np.array([params.body.mass_kg * params.environment.gravity_mps2, 0, 0, 0])
        )
        w = e[:, 11:16]
        old = np.vstack([np.r_[initial, 0.0], w[:-1]])
        J = np.array([p["main_J_kgm2"]] * 4 + [p["tail_J_kgm2"]])
        kq = np.array(
            [params.motor.torque_coefficient_kQ_Nm_per_radps2] * 4
            + [p["kappa_m"] * p["tail_kT"]]
        )
        eta = np.array([p["main_eta"]] * 4 + [p["tail_eta"]])
        shaft = kq * w**3 + 0.5 * J * (w**2 - old**2) / dt
        power = np.maximum(shaft, 0) / eta
        axes = np.zeros((5, 3))
        axes[:4, 2] = [int(r.spin) for r in params.frame.rotors]
        axes[4, 2] = -p["spin"]  # all this batch fixed 180 deg
        Hmid = (J * (old + w) / 2) @ axes
        Hdot = (J * (w - old) / dt) @ axes
        gyro = (
            -Hdot - np.cross(a[:, 11:14], Hmid)
            if p["include_momentum"]
            else np.zeros_like(Hmid)
        )
        tau_main = a[:, [ac.index(k) for k in ["tx_Nm", "ty_Nm", "tz_Nm"]]]
        # Independently replay five isolated RK4 steps using archived inputs.
        errors = []
        for time in [2.7, 2.95, 3.17, 3.60, 5.0]:
            i = int(round(time / dt))
            if i + 1 >= len(a):
                continue

            def derivative(y):
                state = QuadState.from_vector(y)
                angular = (
                    (-Hdot[i] - np.cross(state.angular_velocity_body_radps, Hmid[i]))
                    if p["include_momentum"]
                    else np.zeros(3)
                )
                return state_derivative(
                    state=state,
                    params=params,
                    total_thrust_N=a[i, ac.index("actual_thrust_N")],
                    torque_body_Nm=tau_main[i],
                    force_dist_world_N=state.rotation_wb @ t[i, 4:7],
                    torque_dist_body_Nm=t[i, 7:10] + angular,
                ).as_vector()

            predicted = integrator.step(
                derivative=derivative, state=a[i, 1:14], dt_s=dt
            ).state
            errors.append(float(np.max(np.abs(predicted - a[i + 1, 1:14]))))
        checks = dict(
            finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
            clocks=bool(
                np.array_equal(a[:, 0], e[:, 0])
                and np.allclose(np.diff(a[:, 0]), dt, atol=1e-10)
            ),
            power_ledger=bool(np.allclose(power, e[:, 16:21], atol=1e-7, rtol=0)),
            energy=bool(
                np.allclose(
                    np.cumsum(power.sum(axis=1)) * dt, e[:, -1], atol=1e-7, rtol=0
                )
            ),
            power_ceiling=p["power_cap_W"] is None
            or bool(np.max(power.sum(axis=1)) <= p["power_cap_W"] + 1e-6),
            Hmid=bool(np.allclose(Hmid, e[:, 21:24], atol=1e-12)),
            Hdot=bool(np.allclose(Hdot, e[:, 24:27], atol=1e-9)),
            momentum_torque=bool(np.allclose(gyro, e[:, 27:30], atol=1e-9)),
            physical_step_replay=max(errors, default=0.0) <= 1e-10,
            speed_bounds=bool(
                np.min(w) >= -1e-10
                and np.max(w[:, :4]) <= params.motor.omega_max_radps + 1e-7
            ),
        )
        audits.append(
            dict(
                id=s["id"],
                checks=checks,
                max_sampled_step_error=max(errors, default=0.0),
            )
        )
        rows.append(
            dict(
                id=s["id"],
                vehicle=s["vehicle"],
                passed=s["passed"],
                failed_checks=[k for k, v in s["checks"].items() if not v],
                height_loss_m=s["max_altitude_loss_m"],
                inverted_error_deg=s["inversion_max_error_deg"],
                inverted_rate_radps=s["inversion_max_rate_radps"],
                final_position_m=s["final_window_max"]["position_error_m"],
                model_electric_J=s["model_electric_energy_J"],
                peak_electric_W=s["peak_model_electric_W"],
                power_limited_steps=s["power_limited_steps"],
                clipped_steps=s["compensation_clipped_steps"],
                max_extra_momentum_torque_Nm=float(
                    np.max(np.linalg.norm(gyro, axis=1))
                ),
            )
        )
    regression = differences(
        DATA / "B_replay/physics.npz",
        ROOT
        / "runs/passive_comparison_v2/ground_locked_nominal_L020/nominal/physics.npz",
    )
    regression["passed"] = (
        regression["max_position_difference_m"]
        <= protocol["validation"]["regression_position_m"]
    )
    step = differences(
        DATA / "C_full_P300/physics.npz", DATA / "C_full_P300_dt_half/physics.npz"
    )
    step["passed"] = all(
        step[key] <= protocol["validation"][limit]
        for key, limit in [
            ("max_position_difference_m", "dt_position_m"),
            ("max_attitude_difference_deg", "dt_attitude_deg"),
            ("max_body_rate_difference_radps", "dt_rate_radps"),
        ]
    )
    write_json(OUT / "summary.json", rows)
    with (OUT / "summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(
        OUT / "validation.json",
        dict(
            audits=audits,
            all_trace_audits_passed=all(all(x["checks"].values()) for x in audits),
            regression=regression,
            dt_half=step,
        ),
    )
    with plt.rc_context(
        {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
    ):
        fig, axs = plt.subplots(2, 2, figsize=(11, 8), layout="constrained")
        for name, label, color, ls in [
            ("A_full_P300", "A original", "#555555", ":"),
            ("B_full_P300", "B assembly OFF", "#A33D00", "--"),
            ("C_full_P300", "C tail ON + compensation", "#0072B2", "-"),
        ]:
            a, ac = samples(DATA / name / "physics.npz")
            e, ec = samples(DATA / name / "actuator_physics.npz")
            axs[0, 0].plot(a[:, 0], a[:, 3], label=label, color=color, ls=ls)
            axs[1, 1].plot(e[:, 0], e[:, -1], label=label, color=color, ls=ls)
        for dataset, name, label, color, ls in [
            (DATA, "A_full_P200", "A original / 200 W", "#555555", ":"),
            (EXTRA, "B_full_P200", "B assembly OFF / 200 W", "#A33D00", "--"),
            (DATA, "C_full_P200", "C tail ON / 200 W", "#0072B2", "-"),
        ]:
            e, ec = samples(dataset / name / "actuator_physics.npz")
            axs[1, 0].plot(
                e[:, 0], e[:, 16:21].sum(axis=1), label=label, color=color, ls=ls
            )
        for name, label, ls, color in [
            ("C_slow_static_J0", "No compensation, J=0", "--", "#A33D00"),
            ("C_slow_comp_J0", "Compensation, J=0", ":", "#6A3D9A"),
            ("C_full_P300", "Compensation + J + 300 W", "-", "#0072B2"),
        ]:
            a, ac = samples(DATA / name / "physics.npz")
            mask = (a[:, 0] >= 3.15) & (a[:, 0] < 3.3)
            axs[0, 1].plot(
                a[mask, 0],
                np.linalg.norm(a[mask, 11:14], axis=1),
                label=label,
                ls=ls,
                color=color,
            )
        axs[0, 0].set(
            title="A  Same 300 W budget and rotor inertia model",
            ylabel="Simulated altitude (m)",
        )
        axs[0, 1].set(
            title="B  Inverted rate with slow (90 ms) tail",
            ylabel="Body angular speed (rad/s)",
        )
        axs[0, 1].axhline(1, color="#555555", ls="--")
        axs[1, 0].set(
            title="C  Active shared 200 W propulsion limit",
            ylabel="Model electrical input (W)",
        )
        axs[1, 0].axhline(200, color="#555555", ls="--")
        axs[1, 1].set(
            title="D  300 W cases: model input energy",
            ylabel="Model electrical energy (J)",
        )
        for ax in axs.flat:
            ax.set_xlabel("Python simulation time (s)")
            ax.grid(alpha=0.2)
            ax.legend(fontsize=8)
        fig.suptitle(
            "Response, rotor angular momentum and shared power: explicit assumptions"
        )
        fig.savefig(ROOT / "figures/response_momentum_power.png", dpi=170)
        plt.close(fig)
    paths = [
        p for dataset in [DATA, EXTRA] for p in dataset.rglob("*") if p.is_file()
    ] + [Path(__file__)]
    write_json(
        OUT / "provenance.json",
        {
            str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in paths
        },
    )
    write_json(
        OUT / "field_semantics.json",
        dict(
            physics="main rotor aero wrench and shaft proxy only",
            tail_physics="tail aero wrench and main+tail aero moment; excludes rotor momentum correction",
            full_physical_torque="physics main moment + tail_physics tail moment + actuator_physics momentum_torque at logged start state; RK4 evaluates gyro at each stage",
            electric="actuator_physics electric_W_0..4 and electric_J are the hypothesis model's joint motor electrical input",
        ),
    )
    print(
        json.dumps(
            dict(rows=rows, regression=regression, dt_half=step),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
