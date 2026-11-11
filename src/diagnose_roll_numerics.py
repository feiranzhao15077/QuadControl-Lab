"""Local integration/allocator diagnosis, reusing unmodified research authorities."""
from copy import deepcopy
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import platform
import sys
import traceback
import zipfile

import numpy as np
import scipy

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / "quadcontrol_worktree"
sys.path.insert(0, str(WORK))
from core.params import ParamLoader
from core.state import QuadState
from experiments.tail_auxiliary import dynamic_allocation as da
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.maneuver_baseline import ResearchEnvironment
from experiments.tail_auxiliary.response_power import ResponsePlant
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import RotorCommand, RotorState
from simulation.runner.assembly import SimulationPlant

PLAN = ROOT / "configs/roll_numerical_diagnostic.json"
OUT = ROOT / "runs/roll_numerical_diagnostic_v1"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def data(path):
    with np.load(path) as z:
        return z["samples"]


def calls(folder):
    return [json.loads(s) for s in (folder / "allocation.jsonl").read_text().splitlines()]


def attitude(a, b):
    dot = np.sum(a * b, axis=-1) / (np.linalg.norm(a, axis=-1) * np.linalg.norm(b, axis=-1))
    return np.rad2deg(2 * np.arccos(np.clip(np.abs(dot), 0, 1)))


def state_diff(a, b):
    return dict(position_m=float(np.max(np.linalg.norm(a[:, :3]-b[:, :3], axis=1))),
                attitude_deg=float(np.max(attitude(a[:, 6:10], b[:, 6:10]))),
                body_rate_radps=float(np.max(np.linalg.norm(a[:, 10:13]-b[:, 10:13], axis=1))))


def construct(folder):
    cfg = read(folder / "conditions.json")
    protocol = read(folder.parent / "protocol.json")
    base = ParamLoader().load(folder.parent / "quad_params.yaml")
    params, cg, positions, _ = vehicle_factory(base, protocol, cfg, cfg["physical"])
    return cfg, params, cg, positions


def timeline(folder, half, out, plan):
    aa, bb = calls(folder), calls(half)
    with (folder / "control.csv").open(encoding="utf-8") as f:
        ca = list(csv.DictReader(f))
    with (half / "control.csv").open(encoding="utf-8") as f:
        cb = list(csv.DictReader(f))
    rows = []
    for i, (a, b) in enumerate(zip(aa, bb)):
        assert abs(a["time_s"]-b["time_s"]) < 1e-10
        if not plan["timeline"]["start_s"] <= a["time_s"] <= plan["timeline"]["end_s"]:
            continue
        sa, sb = [np.array([float(c[f"x{k}"]) for k in range(13)]) for c in (ca[i], cb[i])]
        rows.append(dict(time_s=a["time_s"], control_index=i,
            driver_max_difference_radps=float(np.max(np.abs(np.array(a["driver_radps"])-b["driver_radps"]))),
            motor_max_difference_radps=float(np.max(np.abs(np.array(a["old_radps"])-b["old_radps"]))),
            requested_torque_difference_Nm=float(np.linalg.norm(np.array(a["requested_wrench"])[3:]-np.array(b["requested_wrench"])[3:])),
            position_difference_m=float(np.linalg.norm(sa[:3]-sb[:3])),
            attitude_difference_deg=float(attitude(sa[6:10], sb[6:10])),
            body_rate_difference_radps=float(np.linalg.norm(sa[10:]-sb[10:])),
            accepted_1ms=a["accepted"], accepted_half=b["accepted"],
            gate_next_1ms=int(ca[i]["predictive_integral_gate"]),
            gate_next_half=int(cb[i]["predictive_integral_gate"]),
            objective_1ms=a["objective"], objective_half=b["objective"],
            trials_1ms=a["trials"], trials_half=b["trials"]))
    write(out / "timeline.json", rows)
    with (out / "timeline.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    mismatch = next(r for r in rows if r["accepted_1ms"] != r["accepted_half"])
    stats = dict(first_acceptance_mismatch=mismatch,
                 first_driver_difference_gt_10radps=next((r["time_s"] for r in rows if r["driver_max_difference_radps"]>10), None),
                 first_rate_difference_gt_0p15radps=next((r["time_s"] for r in rows if r["body_rate_difference_radps"]>0.15), None),
                 first_next_integral_gate_mismatch=next((r["time_s"] for r in rows if r["gate_next_1ms"]!=r["gate_next_half"]), None),
                 original_trial_status_counts=dict(Counter(str(t["status"]) for a in aa for t in a["trials"])))
    return aa, bb, stats


def fixed_commands(folder, out, plan, records):
    cfg, params, cg, positions = construct(folder)
    saved = data(folder / "physics.npz")
    electric = data(folder / "actuator_physics.npz")
    t0, t1 = plan["fixed_commands"]["start_s"], plan["fixed_commands"]["end_s"]
    start_idx = round(t0 / cfg["physics_dt_s"])
    initial = saved[start_idx, 1:14].copy()
    old = np.array(records[round(t0/cfg["control_dt_s"])]["old_radps"])
    states, summaries = {}, []
    for dt in plan["fixed_commands"]["dt_s"]:
        plant = ResponsePlant(params, cg, positions, deepcopy(cfg["physical"]))
        plant.environment = ResearchEnvironment(cfg)
        plant.tail_w = float(old[4])
        dynamics = SimulationPlant(params=params, rotor_model=plant, initial_rotor_state=RotorState(old[:4]),
            rotor_positions_body_m=positions, dynamics=RigidBodyDynamics(), environment=plant,
            prepared_rotor_wrench=True)
        integrator = RungeKutta4Integrator()
        y = initial.copy(); trace = []; ledger = []
        for k in range(round(t0/dt), round(t1/dt)):
            step = SimulationStep(k, k*dt, dt)
            # Integer indices preserve exact held-control intervals for all dt.
            control = records[k // round(cfg["control_dt_s"]/dt)]
            driver = np.array(control["driver_radps"])
            plant.command = float(plant.kt[4]*driver[4]**2)
            held = dynamics.advance_input(step, y, RotorCommand(driver[:4]**2))
            plant.advance(dt, step.time_s, QuadState.from_vector(y), held.rotor_forces)
            trace.append(np.r_[step.time_s, y])
            ledger.append(np.r_[step.time_s, plant.new, plant.power, plant.fraction])
            y = integrator.step(derivative=lambda z: dynamics.state_derivative(step, z, held), state=y, dt_s=dt).state
        trace.append(np.r_[t1, y])
        a, e = np.asarray(trace), np.asarray(ledger)
        name = f"fixed_{round(dt*1e6)}us"
        np.savez_compressed(out/f"{name}.npz", samples=a,
            columns=np.array(["time_s"]+[f"x{i}" for i in range(13)]))
        np.savez_compressed(out/f"{name}_motors.npz", samples=e,
            columns=np.array(["time_s"]+[f"omega{i}" for i in range(5)]+[f"power{i}_W" for i in range(5)]+["power_fraction"]))
        summary = dict(dt_s=dt, peak_power_W=float(e[:,6:11].sum(axis=1).max()),
                       finite=bool(np.isfinite(a).all() and np.isfinite(e).all()),
                       governor_steps=int(np.sum(e[:,-1] < 1-1e-8)))
        if dt == cfg["physics_dt_s"]:
            original = saved[start_idx:round(t1/dt)+1,1:14]
            summary["archive_state_max_abs"] = float(np.max(np.abs(a[:,1:]-original)))
            summary["archive_motor_max_abs_radps"] = float(np.max(np.abs(e[:,1:6]-electric[start_idx:round(t1/dt),11:16])))
        states[dt] = a
        summaries.append(summary)
    comparisons = []
    for coarse, fine in zip(plan["fixed_commands"]["dt_s"][:-1], plan["fixed_commands"]["dt_s"][1:]):
        a, b = states[coarse], states[fine][::round(coarse/fine)]
        assert np.allclose(a[:,0], b[:,0], atol=1e-12, rtol=0)
        comparisons.append(dict(coarse_dt_s=coarse, fine_dt_s=fine, **state_diff(a[:,1:], b[:,1:])))
    result = dict(runs=summaries, comparisons=comparisons)
    write(out/"fixed_summary.json", result)
    return result


def frozen(folder, row, previous, dt, out, key, previous_delta=0.):
    cfg, params, cg, positions = construct(folder)
    plant = da.DynamicPlant(params, cg, positions, deepcopy(cfg["physical"]))
    plant.observed_old = np.array(row["old_radps"])
    plant.observed_rate = np.array(row["body_rate_radps"])
    plant.previous_x = (np.array(previous["driver_radps"])+previous_delta)/1000
    plant.time, plant.dt, plant.dtc = row["time_s"], dt, cfg["control_dt_s"]
    trial_data = []
    original_minimize = da.minimize
    def instrument(fun, x0, **kwargs):
        result = original_minimize(fun, x0, **kwargs)
        g = kwargs["constraints"]["fun"](result.x)
        lower, upper = np.array(kwargs["bounds"]).T
        trial_data.append(dict(x=result.x.tolist(), start=x0.tolist(),
            constraint_values=g.tolist(), constraint_min=float(g.min()),
            power_excess_W=max(0., float(-g[1:].min()*cfg["physical"]["power_cap_W"]-1e-5)),
            main_cap_excess_N=max(0., float(-g[0]*cfg["max_collective_N"])),
            bound_violation=float(max(0., np.max(lower-result.x), np.max(result.x-upper))),
            success=bool(result.success), status=int(result.status), message=str(result.message),
            objective=float(result.fun), iterations=int(result.nit)))
        return result
    da.minimize = instrument
    try:
        plant(np.array(row["requested_wrench"])[3:], row["requested_wrench"][2], params, cfg["max_collective_N"])
    finally:
        da.minimize = original_minimize
    record = plant.allocation_rows[-1]
    h = da.HorizonModel(plant, plant.observed_old, plant.observed_rate, dt, plant.dtc, cfg["max_collective_N"])
    # Fixed driver cross-step prediction: no optimization or acceptance policy changes.
    driver = np.array(row["driver_radps"])/1000
    w, _, power, _, motors = h.evaluate(driver)
    result = dict(key=key, time_s=row["time_s"], dt_s=dt, previous_delta_radps=previous_delta,
        input_old_radps=plant.observed_old.tolist(), input_body_rate_radps=plant.observed_rate.tolist(),
        input_requested_wrench=row["requested_wrench"], input_previous_driver_radps=(np.array(previous["driver_radps"])+previous_delta).tolist(),
        selected=record, candidates=trial_data,
        same_driver_prediction=dict(wrench=w.tolist(), final_motor_radps=motors[-1].tolist(), peak_power_W=float(power.max())),
        archive_comparison=dict(acceptance_same=record["accepted"]==row["accepted"],
            driver_max_difference_radps=float(np.max(np.abs(np.array(record["driver_radps"])-row["driver_radps"])))))
    write(out/f"{key}.json", result)
    return result


def main():
    OUT.mkdir(exist_ok=False)
    plan = read(PLAN); write(OUT/"protocol.json", plan)
    manifest = dict(status="running", python=platform.python_version(), numpy=np.__version__, scipy=scipy.__version__)
    write(OUT/"manifest.json", manifest)
    inputs = {PLAN, Path(__file__)}
    all_stats, fixed_stats, frozen_stats = {}, {}, []
    try:
        for v in plan["vehicles"]:
            folder = ROOT/plan["input_main"]/f"roll360_hard_{v}"
            half = ROOT/plan["input_half_B" if v=="B" else "input_half_AC"]/f"roll360_hard_{v}_dt_half"
            dest = OUT/v; dest.mkdir()
            for f in [folder, half]:
                inputs.update(f/n for n in ["conditions.json","allocation.jsonl","control.csv","physics.npz","actuator_physics.npz"])
                inputs.update(f.parent/n for n in ["protocol.json","quad_params.yaml","source_snapshot.zip"])
            aa, bb, stats = timeline(folder, half, dest, plan)
            all_stats[v] = stats
            fixed_stats[v] = fixed_commands(folder, dest, plan, aa)
            event = stats["first_acceptance_mismatch"]["control_index"]
            events = [event-1,event] if v=="C" else [event]
            for idx in events:
                for si, rows in enumerate([aa,bb]):
                    for wi, warm in enumerate([aa,bb]):
                        for dt in plan["frozen_solver"]["predictor_dt_s"]:
                            key = f"cycle{idx}_state{si}_warm{wi}_dt{round(dt*1e6)}"
                            frozen_stats.append(dict(vehicle=v, state_source=si, warm_source=wi,
                                **frozen(folder, rows[idx], warm[idx-1], dt, dest, key)))
            if v=="C":
                for suffix, delta in [("repeat",0.),("minus",-1e-10),("plus",1e-10)]:
                    key=f"cycle{event}_{suffix}"
                    frozen_stats.append(dict(vehicle=v,state_source=0,warm_source=0,
                        **frozen(folder, aa[event], aa[event-1], .001, dest, key, delta)))
            print(json.dumps(dict(vehicle=v, first_mismatch_s=stats["first_acceptance_mismatch"]["time_s"], fixed=fixed_stats[v])), flush=True)
        write(OUT/"timeline_summary.json", all_stats)
        write(OUT/"fixed_summary.json", fixed_stats)
        write(OUT/"frozen_summary.json", frozen_stats)
        first = next(r for r in frozen_stats if r["vehicle"]=="C" and r["key"]==f"cycle{event}_state0_warm0_dt1000")
        repeat = next(r for r in frozen_stats if r["key"]==f"cycle{event}_repeat")
        checks = dict(fixed_finite=all(r["finite"] for v in fixed_stats.values() for r in v["runs"]),
            fixed_power=all(r["peak_power_W"]<=300+1e-6 for v in fixed_stats.values() for r in v["runs"]),
            original_state_replay=all(v["runs"][0]["archive_state_max_abs"]<1e-8 for v in fixed_stats.values()),
            original_motor_replay=all(v["runs"][0]["archive_motor_max_abs_radps"]<1e-7 for v in fixed_stats.values()),
            same_input_repeat=first["selected"]==repeat["selected"] and first["candidates"]==repeat["candidates"],
            selected_feasible=all(r["selected"]["selected_constraint_min"]>=-1e-8 for r in frozen_stats))
        write(OUT/"validation.json", checks)
        # Snapshot the unmodified local authorities and the analysis, including failures.
        with zipfile.ZipFile(OUT/"source_snapshot.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for d in ["experiments/tail_auxiliary", "controllers", "core", "simulation"]:
                for f in (WORK/d).rglob("*.py"):
                    z.write(f, "quadcontrol_worktree/"+f.relative_to(WORK).as_posix())
            z.write(Path(__file__), "src/"+Path(__file__).name)
            z.write(PLAN, "configs/"+PLAN.name)
        inputs.update([WORK/"experiments/tail_auxiliary/dynamic_allocation.py", WORK/"experiments/tail_auxiliary/response_power.py"])
        write(OUT/"input_hashes.json", {str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(inputs)})
        manifest.update(status="completed", local_physics_runs=9, frozen_solver_calls=len(frozen_stats), validation=checks)
        print(json.dumps(manifest), flush=True)
    except Exception:
        manifest.update(status="failed", error=traceback.format_exc())
        raise
    finally:
        write(OUT/"manifest.json", manifest)


if __name__=="__main__":
    main()
