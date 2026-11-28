"""Compare fixed boom lengths on the force and torque history of archived flights."""
from copy import deepcopy
from pathlib import Path
import hashlib

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import write_table
from single_axis_model import (ROOT, EY, ParamLoader, ResponsePlant, VectorPlant,
                               direction, direction_prime, rotation_from_quaternion, vehicle_factory)
from stationary_pitch import residual_tail_x
from full_inversion_baseline import read, write


SPEC = ROOT / "configs/pitch_length_wrench.json"


def geometry(base, protocol, length, ref):
    fixed = deepcopy(protocol)
    budget = fixed["mass_assumptions"]["components_mass_g_low_nominal_high"]
    # The factory scales tube mass with L for separately manufactured rods.
    # Cancel that scaling to keep the same material aboard at every station.
    budget["tube_at_0p2m"] = [v * .2 / length for v in budget["tube_at_0p2m"]]
    physical = dict(fixed["physical"], length_m=length, tilt_deg=0, main_lag_s=.03)
    params, cg, pos, meta = vehicle_factory(base, fixed, {"vehicle": "C"}, physical)
    matrix = ResponsePlant(params, cg, pos, physical).matrix[:, :4]
    if abs(meta["mass_kg"] - ref.mass) > 1e-12:
        raise ValueError("Mass changed with boom station")
    if length == ref.meta["length_m"]:
        np.testing.assert_allclose(matrix, ref.main_matrix, atol=1e-12, rtol=0)
        np.testing.assert_allclose(meta["inertia_kgm2"], ref.I0, atol=1e-12, rtol=0)
    return meta, matrix, np.asarray(meta["tail_position_original_m"]) - cg


def get_loads(path, spec, plant, dt):
    with np.load(path / "trajectory.npz") as data:
        states = data["samples"]
    with np.load(path / "actuators.npz") as data:
        actuators = data["samples"]
    start, end = spec["window_s"]
    rows = [r for r in read(path / "controls.json") if start-1e-9 <= r["time_s"] <= end+1e-9]
    period = plant.plan["task"]["control_dt_s"]
    times = np.array([r["time_s"] for r in rows])
    np.testing.assert_allclose(times, start + np.arange(round((end-start)/period)+1)*period, atol=1e-10, rtol=0)
    loads = []
    for row in rows:
        t = row["time_s"]
        i = round(t / dt)
        if abs(states[i, 0]-t) > 1e-10 or abs(actuators[i, 0]-t) > 1e-10:
            raise ValueError("State and applied-driver clocks differ")
        x = states[i, 1:]
        applied = actuators[i, 6:11]
        motor_dot = (applied - x[13:18]) / plant.taus
        wd, _, wrench, inertia, *_ = plant.angular(x, motor_dot, actuators[i, 11])
        desired_wd = np.asarray(row["desired_wdot_radps2"])
        torque = wrench[3:] + (inertia - plant.jperp*np.outer(EY, EY)) @ (desired_wd - wd)
        rot = rotation_from_quaternion(x[6:10])
        world = np.asarray(row["desired_force_world_N"])
        raw = residual_tail_x(rot, world)
        if abs(raw-row["requested_tail_x_N"]) > 1e-9:
            raise ValueError("Independent force reconstruction differs from the logged request")
        loads.append(dict(time_s=t, x=x, rotation=rot, world=world, torque=torque, desired_wd=desired_wd,
                          raw=raw, preview=row["direction_request_x_N"], cmd=row["desired_angle_rad"],
                          actual_fx=wrench[0], actual_tau_y=wrench[4], actual_power_W=actuators[i, 12]))
    return loads


def allocate(loads, plant, meta, matrix, arm, case, mode, allowance):
    times = np.array([v["time_s"] for v in loads])
    fx = np.array([v["preview" if mode == "preview_4N" else "raw"] for v in loads])
    max_tail = plant.kt[4] * plant.wmax[4]**2
    if np.any(np.abs(fx) > max_tail + 1e-10):
        raise ValueError("Recorded input outside 4 N geometric envelope")
    angles = np.arcsin(np.clip(fx / max_tail, -1., 1.))
    if mode == "force_variable":
        if not np.all(fx < 0):
            raise ValueError("The constant-angle example assumes negative window forces")
        angles[:] = np.min(angles)
        tails = fx / np.sin(angles)
    else:
        tails = np.full_like(fx, max_tail)
    if mode == "preview_4N":
        np.testing.assert_allclose(angles, [v["cmd"] for v in loads], atol=1e-10, rtol=0)
    rates = np.gradient(angles, times, edge_order=2)
    pos = np.array(meta["rotor_positions_about_new_CoM_m"])
    front = pos[:, 0] > 0
    rows, speeds = [], []
    for v, alpha, rate, tail in zip(loads, angles, rates, tails, strict=True):
        force = tail * direction(alpha)
        rot = v["rotation"]
        fz = (v["world"][2] - rot[2, 0]*force[0]) / rot[2, 2]
        moment = np.cross(arm, force) - plant.spin * plant.kappa * force
        target = np.r_[fz - force[2], v["torque"] - moment]
        main = np.linalg.solve(matrix[[2, 3, 4, 5]], target)
        total_body = force + np.array([0., 0., main.sum()])
        total_world = rot @ total_body
        main_tau = np.cross(pos, np.column_stack((0*main, 0*main, main))).sum(axis=0)
        main_tau[2] -= np.dot(plant.main_spin * plant.kq[:4]/plant.kt[:4], main)
        residual = float(np.max(abs(main_tau + moment - v["torque"])))
        if residual > 1e-9 or abs(total_world[2] - v["world"][2]) > 1e-9:
            raise ValueError("Independent torque or vertical force reconstruction failed")
        if mode != "preview_4N" and abs(total_world[0]-v["world"][0]) > 1e-9:
            raise ValueError("Fore-aft force reconstruction failed")
        thrust = np.r_[main, tail]
        speeds.append(np.sqrt(thrust / plant.kt) if min(thrust) >= 0 else np.full(5, np.nan))
        limit = plant.plan["power"]["main_command_cap_N"]
        thrust_ok = bool(np.all(thrust >= 0) and np.all(thrust <= plant.kt*plant.wmax**2 + 1e-9)
                         and main.sum() <= limit + 1e-9)
        rows.append(dict(case=case, mode=mode, length_m=meta["length_m"], time_s=v["time_s"],
                         body_fx_N=force[0], delivered_archive_body_fx_N=v["actual_fx"], body_fz_N=fz,
                         required_world_fx_N=v["world"][0], allocated_world_fx_N=total_world[0],
                         required_world_fz_N=v["world"][2], tail_N=tail, angle_deg=np.rad2deg(alpha),
                         rate_degps=np.rad2deg(rate), observed_hinge_deg=np.rad2deg(v["x"][18]),
                         observed_rate_degps=np.rad2deg(v["x"][19]), observed_stage_peak_W=v["actual_power_W"],
                         target_tx_Nm=v["torque"][0], target_ty_Nm=v["torque"][1], target_tz_Nm=v["torque"][2],
                         archived_aero_ty_Nm=v["actual_tau_y"], tail_ty_Nm=moment[1], main_ty_Nm=main_tau[1],
                         front_minus_rear_N=main[front].sum()-main[~front].sum(), main_sum_N=main.sum(),
                         **{f"main_{i}_N": x for i, x in enumerate(main)}, residual_Nm=residual,
                         thrust_ok=thrust_ok, angle_ok=bool(abs(np.rad2deg(alpha)) <= plant.servo["command_limit_deg"]+1e-9)))
    speeds = np.array(speeds)
    omega_dot = np.gradient(speeds, times, axis=0, edge_order=2)
    cap = plant.plan["power"]["common_cap_W"]
    for row, v, alpha, rate, omega, od in zip(rows, loads, angles, rates, speeds, omega_dot, strict=True):
        coupling = np.r_[plant.main_spin * plant.J[:4] * v["desired_wd"][2],
                         plant.spin*plant.J[4]*(v["desired_wd"] @ direction(alpha)
                         + (v["x"][10:13] @ direction_prime(alpha))*rate)]
        steady = float(np.sum(plant.kq*omega**3 / plant.eta) + allowance)
        sampled = float(np.sum(np.maximum((plant.kq*omega**2 + plant.J*od + coupling)*omega, 0) / plant.eta) + allowance)
        row.update(steady_W=steady if np.isfinite(steady) else None,
                   sampled_W=sampled if np.isfinite(sampled) else None,
                   trim_power_ok=bool(row["angle_ok"] and row["thrust_ok"] and steady <= cap and sampled <= cap))
    return rows


def summary(rows):
    def arr(k):
        return np.array([r[k] for r in rows], dtype=float)
    a, t = arr("angle_deg"), arr("time_s")
    steps = np.diff(a)
    main = np.column_stack([arr(f"main_{i}_N") for i in range(4)])
    return dict(case=rows[0]["case"], mode=rows[0]["mode"], length_m=rows[0]["length_m"],
                n=len(t), passed_samples=sum(r["trim_power_ok"] for r in rows),
                thrust_failures=sum(not r["thrust_ok"] for r in rows),
                power_unpriced_with_valid_thrust=sum(r["thrust_ok"] and r["sampled_W"] is None for r in rows),
                max_abs_angle_deg=max(abs(a)), travel_deg=sum(abs(steps)),
                peak_tick_rate_degps=max(abs(steps / np.diff(t))),
                initial_gap_deg=abs(a[0]-rows[0]["observed_hinge_deg"]),
                main_min_N=main.min(), main_max_N=main.max(), peak_main_sum_N=max(arr("main_sum_N")),
                max_abs_front_rear_N=max(abs(arr("front_minus_rear_N"))),
                peak_steady_W=np.nanmax(arr("steady_W")), peak_sampled_W=np.nanmax(arr("sampled_W")),
                min_tail_N=min(arr("tail_N")), max_tail_N=max(arr("tail_N")))


def plot(records, spec, out):
    fig, axes = plt.subplots(1, 2, figsize=(10.7, 4.1), layout="constrained")
    case = "slow15_1ms"
    series = [r for r in records if r["case"] == case and r["mode"] == "force_4N" and r["length_m"] == .2]
    t = [r["time_s"] for r in series]
    axes[0].plot(t, [r["angle_deg"] for r in series], color="#0072B2", label="前后力要求，三个长度重合")
    axes[0].plot(t, [r["observed_hinge_deg"] for r in series], color="#AB501C", ls="--", label="20 cm 基线实际尾角")
    axes[0].set(ylabel="尾角（°）", title="4 N 平台下的角度需求")
    for length, color, style in zip(spec["lengths_m"], ("#16826B", "#0072B2", "#AB501C"), ("--", "-", ":"), strict=True):
        selected = [r for r in records if r["case"]==case and r["mode"]=="force_4N" and r["length_m"]==length]
        vals = [r["front_minus_rear_N"] for r in selected]
        axes[1].plot(t, vals, color=color, ls=style, label=f"{length*100:.0f} cm")
        failed = [r for r in selected if not r["thrust_ok"]]
        if failed:
            axes[1].scatter([r["time_s"] for r in failed], [r["front_minus_rear_N"] for r in failed],
                            marker="x", s=19, color=color, label="主桨推力越界")
    axes[1].set(ylabel="前两桨减后两桨的推力（N）", title="同一力矩下的主桨配平")
    for ax in axes:
        ax.set_xlabel("仿真时间（s）")
        ax.legend(frameon=False, fontsize=9)
        ax.grid(axis="y", alpha=.18)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("固定尾杆长度对照 · 舵机慢 15% · 读取 1 ms 原轨迹")
    fig.savefig(ROOT / "figures" / f"{out.name}.png", dpi=170)
    plt.close(fig)


def main():
    spec = read(SPEC)
    parent = ROOT / spec["source_run"]
    out = ROOT / "runs" / spec["study_id"]
    out.mkdir(exist_ok=False)
    write(out / "conditions.json", spec)
    records, summaries, geometries = [], [], {}
    files = {SPEC, Path(__file__), parent / "manifest.json"}
    for case in spec["cases"]:
        path = parent / case
        files.update(path / f for f in ("case_plan.json", "trajectory.npz", "actuators.npz", "vehicle.json", "controls.json", "summary.json"))
        plan = read(path / "case_plan.json")
        source = ROOT / plan["source"]
        files.update((source / "protocol.json", source / "quad_params.yaml"))
        vehicle = read(path / "vehicle.json")
        plant = VectorPlant(plan, "C")
        if plant.servo != vehicle["servo"]:
            raise ValueError("Servo differs from archived vehicle")
        base = ParamLoader().load(source / "quad_params.yaml")
        protocol = read(source / "protocol.json")
        loads = get_loads(path, spec, plant, vehicle["physics_dt_s"])
        for length in spec["lengths_m"]:
            meta, matrix, arm = geometry(base, protocol, length, plant)
            geometries[str(length)] = meta
            for mode in ("force_4N", "preview_4N", "force_variable"):
                rows = allocate(loads, plant, meta, matrix, arm, case, mode, spec["hinge_allowance_W"])
                records.extend(rows)
                summaries.append(summary(rows))
    write_table(out / "loads_and_allocation.csv", records)
    write_table(out / "summary.csv", summaries)
    write(out / "geometries.json", geometries)
    with plt.rc_context({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"], "axes.unicode_minus": False}):
        plot(records, spec, out)
    write(out / "manifest.json", dict(status="completed", new_flights=0, cases=spec["cases"],
          samples=len(records), feasible_samples=sum(r["trim_power_ok"] for r in records),
          max_reconstructed_torque_error_Nm=max(r["residual_Nm"] for r in records),
          input_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}))


if __name__ == "__main__":
    main()
