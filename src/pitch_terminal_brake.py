"""Forward stopping-position guard for the second prescribed pitch reversal."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
import hashlib
import traceback
import zipfile

import matplotlib.pyplot as plt
import numpy as np

from pitch_double_reversal import ROOT, SequenceController, casepath, pitch, pitch_ticks, read, write, write_table
from pitch_rate_scaled_preview import outcome

SPEC = ROOT / "configs/pitch_terminal_brake.json"
RUN = ROOT / "runs/pitch_terminal_brake_v1"


class BrakeController(SequenceController):
    def command(self, t, x):
        self.diagnostics = {}
        driver, angle, row = super().command(t, x)
        return driver, angle, row | self.diagnostics

    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        base, lead = super().pitch_tail_direction_request(t, x, requested_fx, tail)
        plan = self.p.plan
        spec = plan["terminal_brake"]
        start, end = spec["active_window_s"]
        if not start <= t < end or x[3] <= 0.:
            return base, lead

        angle = np.deg2rad(spec["target_angle_deg"])
        target_fx = tail * np.sin(angle)
        hold = pitch.pitch_reference(plan["sequence"]["reversals_s"][1][1], plan)
        decel = -(target_fx / self.p.mass + self.p.g * np.sin(hold)) / np.cos(hold)
        if decel <= 0:
            raise ValueError("Brake target cannot stop forward motion in the assumed hold")
        wait = max(0., x[18] - angle) / np.deg2rad(self.p.servo["rate_command_degps"])
        predicted = x[0] + wait * x[3] + x[3]**2 / (2 * decel)
        outer = plan["acceptance"]["max_position_error_m"]
        inner = spec["ramp_from_limit_fraction"] * outer
        weight = np.clip((predicted - inner) / (outer - inner), 0., 1.)
        correction = -weight * max(0., base - target_fx)
        self.diagnostics = dict(brake_stop_x_m=predicted, brake_wait_s=wait,
                                brake_deceleration_mps2=decel, brake_weight=weight,
                                brake_base_x_N=base, brake_correction_N=correction)
        return float(base + correction), lead


def prepare(spec):
    base = casepath(ROOT / spec["baselines"]["nominal"], spec["steps_s"][0])
    ctrl = read(base / "controller_plan.json")
    deps = [SPEC]
    for kind in ("baselines", "earlier_fixed"):
        for stem in spec[kind].values():
            parent = (ROOT / stem).parent
            if read(parent / "manifest.json")["status"] != "completed":
                raise ValueError(f"Incomplete historical batch {parent}")
            for name, digest in read(parent / "input_hashes.json").items():
                if name.endswith(".py") and hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
                    raise ValueError(f"Source changed since historical flight: {name}")
            for dt in spec["steps_s"]:
                path = casepath(ROOT / stem, dt)
                if kind == "baselines" and read(path / "controller_plan.json") != ctrl:
                    raise ValueError("Unmatched historical controller")
                deps.extend(path/f for f in ("vehicle.json", "case_plan.json", "trajectory.npz", "summary.json", "controls.json"))
                if kind == "baselines":
                    deps.append(path / "controller_plan.json")
    ctrl["terminal_brake"] = spec
    pitch.archive(RUN, dict(ctrl, study_id=spec["study_id"], date=spec["date"], budget=spec["budget"]))
    hashes = read(RUN / "input_hashes.json")
    with zipfile.ZipFile(RUN / "source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC, SPEC.relative_to(ROOT).as_posix())
    hashes.update({f.relative_to(ROOT).as_posix(): hashlib.sha256(f.read_bytes()).hexdigest() for f in deps})
    write(RUN / "input_hashes.json", hashes)
    return ctrl


def fly(ctrl, spec, name, dt):
    old = casepath(ROOT / spec["baselines"][name], dt)
    path = casepath(RUN / name, dt)
    physical = read(old / "case_plan.json")
    model = pitch.VectorPlant(ctrl, "C", False)
    write(RUN / (path.name + "_conditions.json"), dict(physical=physical, controller=ctrl))

    def controller(plant):
        if plant.servo is model.servo or plant.servo != read(old / "vehicle.json")["servo"]:
            raise ValueError("Plant/forecast separation or archived physical plan differs")
        return BrakeController(model)

    with pitch.installed(), (RUN / (path.name + ".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = controller
        result = pitch.legacy.flight(physical, path, "C", dt, slow=False)
    write(path / "case_plan.json", physical)
    write(path / "controller_plan.json", ctrl)
    return path.name, result["task_passed"]


def paired_checks(path, old):
    rows, prev = pitch_ticks(path), pitch_ticks(old)
    n = min(len(rows), len(prev))
    if not n or [r["time_s"] for r in rows[:n]] != [r["time_s"] for r in prev[:n]]:
        raise ValueError("Different control clocks")
    active = [r for r in rows if abs(r.get("brake_correction_N", 0.)) > 1e-10]
    start = active[0]["time_s"] if active else np.inf
    with np.load(path/"trajectory.npz") as a, np.load(old/"trajectory.npz") as b:
        s, baseline = a["samples"], b["samples"]
    length = min(len(s), len(baseline))
    prefix = min(length, np.searchsorted(s[:,0], start, side="right"))
    checks = dict(prefix_max_abs=float(np.max(np.abs(s[:prefix]-baseline[:prefix]))),
                  thrust_schedule_max_N=max(abs(r["tail_target_N"]-p["tail_target_N"]) for r,p in zip(rows,prev)),
                  preview_max_s=max(abs(r["tail_angle_preview_s"]-p["tail_angle_preview_s"]) for r,p in zip(rows,prev)),
                  force_identity_max_N=max(abs((r["direction_request_x_N"]-r["requested_tail_x_N"])
                      -(p["direction_request_x_N"]-p["requested_tail_x_N"])-r.get("brake_correction_N",0.))
                      for r,p in zip(rows,prev)))
    if max(checks.values()) > 1e-9:
        raise ValueError(f"Unequal paired inputs or unmatched control correction: {checks}")
    plan = read(path/"case_plan.json")
    dt = read(path/"summary.json")["physics_dt_s"]
    origin = [0., 0., plan["task"]["altitude_m"]]
    checks["common_end_s"] = s[length-1,0]
    checks["common_peak_m"] = {label: float(np.linalg.norm(arr[:length,1:4]-origin,axis=1).max())
                               for label,arr in (("fixed",baseline),("brake",s))}
    checks["active_ticks"] = len(active)
    checks["active_time_s"] = len(active)*plan["task"]["control_dt_s"]
    checks["max_extra_backward_request_N"] = max((-r["brake_correction_N"] for r in active),default=0.)
    checks["first_correction"] = None
    if active:
        r = active[0]
        state = s[round(start/dt)]
        checks["first_correction"] = dict(time_s=start, x_m=state[1], vx_mps=state[4],
                measured_deg=np.rad2deg(state[19]), requested_deg=np.rad2deg(r["desired_angle_rad"]),
                predicted_stop_x_m=r["brake_stop_x_m"], estimate_decel_mps2=r["brake_deceleration_mps2"])
    write(path / "pair_checks.json", checks)


def plot(spec):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (pos, hinge) = plt.subplots(2, 1, figsize=(8, 5.8), layout="constrained")
    for stem, label, color, style in ((ROOT/spec["baselines"]["slow15"], "固定提前", "#9E481E", "--"),
                                      (RUN/"slow15", "加提前制动", "#0072A8", "-")):
        path = casepath(stem, .001)
        with np.load(path/"trajectory.npz") as trace:
            states = trace["samples"]
        pos.plot(states[:,0], states[:,1]*100, style, color=color, label=label)
        hinge.plot(states[:,0], np.rad2deg(states[:,19]), style, color=color, label=label+"实际角度")
        if stem.parent == RUN:
            rows = pitch_ticks(path)
            hinge.step([r["time_s"] for r in rows], np.rad2deg([r["desired_angle_rad"] for r in rows]),
                       where="post", color="#595959", lw=1., alpha=.85, label="加制动后的角度指令")
    for y in (-20, 20):
        pos.axhline(y, color="#666", ls=":", lw=1)
    pos.set(xlabel="仿真时间（s）", ylabel="前后位置（cm）", xlim=(0,12))
    hinge.set(xlabel="第二次换向附近的仿真时间（s）", ylabel="尾桨角度（°）", xlim=(5.5,8.2))
    for ax in (pos,hinge):
        ax.axvspan(5.75,7,color="#84949B",alpha=.16)
        ax.legend(frameon=False,ncol=3,fontsize=8)
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.2)
    fig.suptitle("慢 15% 舵机的闭环仿真（1 ms），正值表示向前")
    fig.savefig(ROOT / "figures/pitch_terminal_brake.png", dpi=170)
    plt.close(fig)


def main():
    spec = read(SPEC)
    RUN.mkdir(exist_ok=False)
    status = dict(status="running", new_flights={}, reused=[])
    write(RUN/"manifest.json",status)
    try:
        ctrl = prepare(spec)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = [pool.submit(fly,ctrl,spec,name,dt) for name in spec["baselines"] for dt in spec["steps_s"]]
            for job in as_completed(jobs):
                name, passed = job.result()
                status["new_flights"][name] = dict(task_passed=passed)
                write(RUN/"manifest.json",status)
                print(name,passed,flush=True)
        rows, refinements = [], {}
        for name, stem in spec["baselines"].items():
            paths = []
            for dt in spec["steps_s"]:
                old = casepath(ROOT/stem,dt)
                earlier = casepath(ROOT/spec["earlier_fixed"][name],dt)
                path = casepath(RUN/name,dt)
                paths.append(path)
                paired_checks(path,old)
                status["reused"].extend(f.relative_to(ROOT).as_posix() for f in (earlier,old))
                rows.extend(outcome(f,name,policy) for f,policy in
                            ((earlier,"fixed169"),(old,"fixed188"),(path,"brake188")))
            diff = pitch.compare_steps(ctrl,*paths)
            diff["same_gates"] = read(paths[0]/"summary.json")["checks"] == read(paths[1]/"summary.json")["checks"]
            refinements[name] = diff
        write_table(RUN/"comparison.csv",rows)
        write(RUN/"refinement.json",refinements)
        plot(spec)
        status["status"] = "completed"
        status["refinement_consistent"] = all(d["passed"] and d["same_gates"] for d in refinements.values())
    except Exception:
        status["status"] = "failed"
        (RUN/"error.txt").write_text(traceback.format_exc(),encoding="utf-8")
        raise
    finally:
        write(RUN/"manifest.json",status)


if __name__ == "__main__":
    main()
