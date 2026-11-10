"""Summarize saved Python traces and a labelled algebraic tail wrench interface."""

import csv
import hashlib
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "runs/passive_comparison_v2"
OUT = ROOT / "runs/passive_analysis_v1"
WORKTREE = ROOT / "quadcontrol_worktree"
sys.path.insert(0, str(WORKTREE))
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import mixing_matrix
from core.params import ParamLoader


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, value):
    path.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def samples(path):
    with np.load(path) as archive:
        return archive["samples"], archive["columns"].tolist()


def differences(first, second):
    left, lc = samples(first)
    right, rc = samples(second)
    # Compare every coarse physics timestamp, no trajectory interpolation.
    li = np.rint(left[:, 0] / 0.0005).astype(int)
    ri = np.rint(right[:, 0] / 0.0005).astype(int)
    common, il, ir = np.intersect1d(li, ri, return_indices=True)
    a = left[il][:, [lc.index(f"x{i}") for i in range(13)]]
    b = right[ir][:, [rc.index(f"x{i}") for i in range(13)]]
    qa, qb = a[:, 6:10], b[:, 6:10]
    cosine = np.abs(np.sum(qa * qb, axis=1)) / (
        np.linalg.norm(qa, axis=1) * np.linalg.norm(qb, axis=1)
    )
    return dict(
        matched_physics_samples=len(common),
        max_position_difference_m=float(
            np.max(np.linalg.norm(a[:, :3] - b[:, :3], axis=1))
        ),
        max_attitude_difference_deg=float(
            np.max(np.rad2deg(2 * np.arccos(np.clip(cosine, 0, 1))))
        ),
        max_body_rate_difference_radps=float(
            np.max(np.linalg.norm(a[:, 10:] - b[:, 10:], axis=1))
        ),
    )


def main():
    if read_json(DATA / "manifest.json")["status"] != "completed":
        raise RuntimeError("Wait for the entire declared batch to finish")
    OUT.mkdir(exist_ok=False)
    protocol = read_json(DATA / "protocol.json")
    summaries = read_json(DATA / "summary.json")
    params = ParamLoader().load(WORKTREE / "configs/quad_params.yaml")
    base = next(row for row in summaries if row["vehicle_variant"] == "baseline_replay")
    base_inertia = inertia_tensor_body_kgm2(params)
    rows, physical_checks = [], []
    for entry in summaries:
        folder = DATA / entry["vehicle_variant"] / entry["id"]
        vehicle = read_json(folder.parent / "vehicle.json")
        dense, columns = samples(folder / "physics.npz")
        at = lambda name: dense[:, columns.index(name)]
        dt = read_json(folder / "conditions.json")["physics_dt_s"]
        n = dense[:, [columns.index(f"n_cmd{i}") for i in range(4)]]
        omega = dense[:, [columns.index(f"omega{i}") for i in range(4)]]
        positions = np.array(vehicle.get("rotor_positions_about_new_CoM_m", []))
        if positions.size == 0:
            from core.mixer.geometry import rotor_positions_body_m

            positions = rotor_positions_body_m(params)
        thrust = params.motor.thrust_coefficient_kT_N_per_radps2 * omega**2
        torque = np.cross(
            positions[None, :, :],
            np.stack([np.zeros_like(thrust), np.zeros_like(thrust), thrust], axis=-1),
        ).sum(axis=1)
        signs = np.array([int(rotor.spin) for rotor in params.frame.rotors])
        torque[:, 2] += (
            -params.motor.torque_coefficient_kQ_Nm_per_radps2 * omega**2 @ signs
        )
        torque_logged = dense[
            :, [columns.index(k) for k in ["tx_Nm", "ty_Nm", "tz_Nm"]]
        ]
        torque_error = float(np.max(np.abs(torque - torque_logged)))
        checks = dict(
            finite=bool(np.isfinite(dense).all()),
            physics_clock=bool(
                np.allclose(np.diff(dense[:, 0]), dt, atol=1e-10, rtol=0)
            ),
            commands_bounded=bool(
                np.min(n) >= -1e-8
                and np.max(n) <= params.motor.omega_max_radps**2 + 1e-7
            ),
            rotor_speeds_bounded=bool(
                np.min(omega) >= -1e-8
                and np.max(omega) <= params.motor.omega_max_radps + 1e-7
            ),
            actual_thrust=bool(
                np.allclose(np.sum(thrust, axis=1), at("actual_thrust_N"), atol=1e-10)
            ),
            actual_CoM_torque=torque_error <= 1e-10,
        )
        physical_checks.append(
            dict(
                variant=entry["vehicle_variant"],
                case=entry["id"],
                checks=checks,
                max_torque_residual_Nm=torque_error,
            )
        )
        row = dict(
            variant=entry["vehicle_variant"],
            case=entry["id"],
            passed=entry["passed"],
            abort_reason=entry["abort_reason"],
            added_mass_g=1000 * vehicle["added_mass_kg"],
            cg_shift_aft_mm=-1000 * vehicle.get("cg_relative_original_m", [0, 0, 0])[0],
            pitch_inertia_increase_percent=100
            * (
                np.array(vehicle.get("inertia_kgm2", base_inertia))[1, 1]
                / base_inertia[1, 1]
                - 1
            ),
            inversion_error_deg=entry["inversion_max_error_deg"],
            inversion_rate_radps=entry["inversion_max_rate_radps"],
            altitude_loss_m=entry["max_altitude_loss_m"],
            peak_to_trough_m=float(np.max(at("x2")) - entry["min_altitude_m"]),
            final_window_position_m=entry["final_window_max"]["position_error_m"],
            shaft_energy_proxy_J=entry["shaft_energy_proxy_J"],
            energy_vs_nominal_baseline_percent=100
            * (entry["shaft_energy_proxy_J"] / base["shaft_energy_proxy_J"] - 1)
            if entry["id"] == "nominal"
            else None,
            scaled_control_cycles=entry["torque_scaled_cycles"],
            upper_bound_command_physics_steps=int(
                np.count_nonzero(
                    np.any(n >= params.motor.omega_max_radps**2 - 1e-7, axis=1)
                )
            ),
        )
        rows.append(row)
    with (OUT / "summary.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(OUT / "summary.json", rows)

    root = DATA / "ground_locked_nominal_L020"
    convergence = differences(
        root / "nominal/physics.npz", root / "nominal_dt_half/physics.npz"
    )
    regression = differences(
        DATA / "baseline_replay/nominal/physics.npz",
        ROOT / "runs/baseline_closed_loop_dev_v1/nominal/physics.npz",
    )
    for result, limits in [
        (convergence, protocol["numerical_diagnostic"]),
        (regression, protocol["baseline_regression"]),
    ]:
        result["checks"] = {
            key: result[key] <= value
            for key, value in limits.items()
            if key.startswith("max_")
        }
        result["passed"] = all(result["checks"].values())
    write_json(
        OUT / "validation.json",
        dict(
            trace_checks=physical_checks,
            all_trace_checks_passed=all(
                all(row["checks"].values()) for row in physical_checks
            ),
            dt_half=convergence,
            zero_mass_regression=regression,
            unit_tests="9 passed before batch (5 reference/runner, 4 mass/origin/feasibility invariants)",
        ),
    )

    # Algebraic interface, explicitly separate from dynamic flight evidence.
    vehicle = read_json(DATA / "ground_locked_nominal_L020/vehicle.json")
    cg = np.array(vehicle["cg_relative_original_m"])
    r = np.array([-0.2, 0, 0]) - cg
    kappa = 0.012  # one archived sensitivity value, not an identified rotor constant
    algebra = []
    main = mixing_matrix(params)
    main6 = np.zeros((6, 4))
    main6[2] = main[0] / params.motor.thrust_coefficient_kT_N_per_radps2
    main6[3:] = main[1:] / params.motor.thrust_coefficient_kT_N_per_radps2
    for i in range(4):
        main6[3:, i] -= np.cross(cg, [0, 0, 1])
    for angle in [0, 90, 180, 270]:
        direction = np.array([np.sin(np.deg2rad(angle)), 0, np.cos(np.deg2rad(angle))])
        for spin in [-1, 1]:
            moment = np.cross(r, direction) - spin * kappa * direction
            tail = np.r_[direction, moment]
            matrix = np.column_stack([main6, tail])
            algebra.append(
                dict(
                    tilt_deg=angle,
                    spin_sign=spin,
                    tail_arm_about_CoM_m=r.tolist(),
                    force_direction=direction.tolist(),
                    moment_per_newton_Nm_per_N=moment.tolist(),
                    example_at_4N_wrench=(4 * tail).tolist(),
                    instantaneous_matrix_rank=int(
                        np.linalg.matrix_rank(matrix, tol=1e-10)
                    ),
                    matrix_columns_per_N=matrix.tolist(),
                )
            )
    write_json(
        OUT / "tail_wrench_interface.json",
        dict(
            evidence="algebraic force/moment and instantaneous rank calculation; NOT a powered-tail closed-loop simulation",
            coordinate_frame="body FLU, origin full-assembly CoM",
            kappa_assumption_m=kappa,
            formula="d=[sin(alpha),0,cos(alpha)]; f=T*d; tau=r_cross_f-spin*kappa*T*d",
            no_servo_or_joint_allocation_decided=True,
            rows=algebra,
        ),
    )

    with plt.rc_context(
        {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
    ):
        fig, axes = plt.subplots(2, 2, figsize=(11.5, 8), layout="constrained")
        styles = ["-", "--", "-.", ":"]
        colors = ["#0072B2", "#A33D00", "#009E73", "#6A3D9A"]
        selected = [
            "baseline_replay",
            "ground_locked_nominal_L020",
            "inflight_active_high_L020",
            "ground_locked_nominal_L030",
        ]
        labels = [
            "Original",
            "Locked nominal, tail OFF",
            "Active high mass, frozen / OFF",
            "Locked nominal, 0.30 m / OFF",
        ]
        for name, label, style, color in zip(selected, labels, styles, colors):
            folder = DATA / name / "nominal"
            with (folder / "control.csv").open(encoding="utf-8") as file:
                control = list(csv.DictReader(file))
            t = np.array([float(row["time_s"]) for row in control])
            get = lambda key: np.array([float(row[key]) for row in control])
            axes[0, 0].plot(t, get("x2"), label=label, ls=style, color=color)
            axes[0, 1].plot(
                t, get("attitude_inverted_error_deg"), ls=style, color=color
            )
            axes[1, 0].plot(t, get("shaft_energy_proxy_J"), ls=style, color=color)
            axes[1, 1].plot(t, get("position_error_m"), ls=style, color=color)
        axes[0, 0].axhline(8, ls=":", color="#555555", lw=1)
        axes[0, 0].set(title="A  Actual simulated altitude", ylabel="Altitude (m)")
        axes[0, 0].legend(fontsize=8)
        axes[0, 1].axhline(8, ls="--", color="#555555", lw=1)
        axes[0, 1].axvspan(3.15, 3.30, color="#999999", alpha=0.18)
        axes[0, 1].set(
            title="B  Inverted reference interval (shaded)",
            xlim=(3.10, 3.35),
            ylim=(0, 12),
            ylabel="Distance to inverted attitude (deg)",
        )
        axes[1, 0].set(
            title="C  Shaft energy proxy, not battery energy",
            ylabel="Integrated Q omega (J)",
        )
        axes[1, 1].axhline(0.5, ls="--", color="#555555", lw=1)
        axes[1, 1].axvspan(14.95, 15.95, color="#999999", alpha=0.18)
        axes[1, 1].set(
            title="D  Position recovery (final interval shaded)",
            ylabel="Distance to initial position (m)",
        )
        for ax in axes.flat:
            ax.set_xlabel("Python simulation time (s)")
            ax.grid(alpha=0.2)
        fig.suptitle(
            "Tail assembly OFF: mass / CoM / inertia costs with original QuadControl kernels"
        )
        fig.savefig(ROOT / "figures/passive_comparison.png", dpi=170)
        plt.close(fig)
    paths = [path for path in DATA.rglob("*") if path.is_file()]
    paths += [
        ROOT / "runs/baseline_closed_loop_dev_v1/nominal/physics.npz",
        Path(__file__),
    ]
    write_json(
        OUT / "provenance.json",
        dict(
            inputs={
                str(path.relative_to(ROOT)): hashlib.sha256(
                    path.read_bytes()
                ).hexdigest()
                for path in paths
            },
            plot_source="actual saved control.csv; no resimulation, filtering or interpolation",
            figure="figures/passive_comparison.png",
            case_count=len(rows),
        ),
    )
    print(
        json.dumps(
            dict(rows=rows, convergence=convergence, regression=regression),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
