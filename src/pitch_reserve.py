"""Matched pitch maneuvers with a fixed or demand-dependent tail magnitude."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
from pathlib import Path
import hashlib
import inspect
import traceback
import zipfile

import stationary_pitch as pitch
import numpy as np

ROOT = pitch.ROOT
SPEC = ROOT / "configs/pitch_reserve.json"
RUN = ROOT / "runs/pitch_reserve_v1"
read, write = pitch.read, pitch.write


class ReserveController(pitch.PitchController):
    def pitch_tail_thrust(self, t, requested_fx):
        plan = self.p.plan
        spec = plan["reserve"]
        start, stop = plan["pitch_study"]["pitch_window_s"]
        edge = min(t - start, stop - t) / spec["transition_s"]
        available = spec["base_N"] + (spec["cap_N"] - spec["base_N"]) * pitch.legacy.smooth(edge)
        if plan["case"]["law"] == "high":
            return float(available)
        minimum = abs(requested_fx) / np.sin(np.deg2rad(spec["preferred_angle_deg"]))
        return float(np.clip(minimum, spec["base_N"], available))


def load_plan():
    plan = pitch.load_plan()
    plan["reserve"] = read(SPEC)
    plan["study_id"] = plan["reserve"]["study"]
    plan["budget"] = plan["reserve"]["budget"]
    return plan


def baseline_checks(plan, out):
    base = ROOT / plan["reserve"]["source"]
    previous = read(base / "plan.json")
    expected_hashes = read(base / "input_hashes.json")
    common = [key for key in expected_hashes if key.startswith("quadcontrol_worktree/")
              or key in ["src/single_axis_dynamic.py", "src/single_axis_model.py",
                         "src/servo_response.py", "src/attitude_priority.py"]]
    # Reconstitute the exact previous command text at the single new override point.
    command = inspect.getsource(pitch.PitchController.command)
    old_command = command.replace("self.pitch_tail_thrust(t, requested_fx)", "task['tail_bias_N']")
    with zipfile.ZipFile(base / "source_snapshot.zip") as archive:
        old_source = archive.read("src/stationary_pitch.py").decode().replace("\r\n", "\n")
    checks = {
        "inherited_conditions": all(plan[k] == previous[k] for k in
                ["task", "controller", "acceptance", "pitch_study", "power", "module", "servo", "source"]),
        "physical_hashes": all(hashlib.sha256((ROOT / k).read_bytes()).hexdigest() == expected_hashes[k] for k in common),
        "unchanged_command_except_magnitude": old_command in old_source,
    }
    trial = deepcopy(plan)
    trial["case"] = {"law": "demand"}
    ctrl = ReserveController(pitch.VectorPlant(trial, "C"))
    checks["schedule"] = all(abs(ctrl.pitch_tail_thrust(t, f) - expected) < 1e-12 for t, f, expected in
                              [(2, 3, 2), (3, 0, 2), (3, 99, 4), (8.8, -99, 3), (9, 3, 2)])
    checks["symmetric"] = ctrl.pitch_tail_thrust(4, 1.8) == ctrl.pitch_tail_thrust(4, -1.8)
    checks["hardware_cap"] = abs(ctrl.p.kt[4] * ctrl.p.wmax[4]**2 - plan["reserve"]["cap_N"]) < 1e-10
    write(out / "preflight.json", {k: bool(v) for k, v in checks.items()})
    if not all(checks.values()):
        raise RuntimeError(f"Preflight failed: {checks}")


def fly(case, dt):
    plan = load_plan()
    plan["case"] = case
    plan["response_horizon_s"] = case["horizon_s"]
    suffix = "1ms" if dt == .001 else "0p5ms"
    name = f"{case['name']}_{suffix}"
    path = RUN / name
    write(RUN / f"{name}_conditions.json", plan)
    with pitch.installed(), (RUN / f"{name}.log").open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = ReserveController
        summary = pitch.legacy.flight(plan, path, "C", dt, case["slow"])
    write(path / "case_plan.json", plan)
    return name, summary


def main():
    plan = load_plan()
    RUN.mkdir(exist_ok=False)
    pitch.archive(RUN, plan)
    relative = SPEC.relative_to(ROOT).as_posix()
    hashes = read(RUN / "input_hashes.json")
    hashes[relative] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    with zipfile.ZipFile(RUN / "source_snapshot.zip", "a", zipfile.ZIP_DEFLATED) as archive:
        archive.write(SPEC, relative)
    write(RUN / "input_hashes.json", hashes)
    summaries, refinement = {}, {}
    manifest = {"status": "running", "new_trajectories": 0}
    write(RUN / "manifest.json", manifest)
    try:
        baseline_checks(plan, RUN)
        cases = plan["reserve"]["cases"]
        with ProcessPoolExecutor(max_workers=3) as pool:
            for dt in [.001, .0005]:
                jobs = {pool.submit(fly, case, dt): case for case in cases}
                for job in as_completed(jobs):
                    case = jobs[job]
                    name, summary = job.result()
                    summaries[name] = summary
                    if dt == .0005:
                        result = pitch.compare_steps(plan, RUN / (case["name"] + "_1ms"), RUN / name)
                        result["half_task_passed"] = summary["task_passed"]
                        refinement[case["name"]] = result
                    elif not summary["task_passed"]:
                        refinement[case["name"]] = {"status": "skipped after failed task"}
                    manifest["new_trajectories"] = len(summaries)
                    write(RUN / "summaries.json", summaries)
                    write(RUN / "refinement.json", refinement)
                    write(RUN / "manifest.json", manifest)
                    print(name, summary["task_passed"], summary["max_position_error_m"],
                          summary["electrical_energy_J"], flush=True)
                if dt == .001:
                    cases = [c for c in cases if summaries[c["name"] + "_1ms"]["task_passed"]]
        manifest["status"] = "completed"
    except Exception:
        manifest["status"] = "failed"
        (RUN / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(RUN / "manifest.json", manifest)


if __name__ == "__main__":
    main()
