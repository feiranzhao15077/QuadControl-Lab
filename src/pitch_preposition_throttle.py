"""Prepare the tail angle while modulating thrust in four paired physical flights."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from importlib.metadata import version
from pathlib import Path
import subprocess
import sys
import traceback
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from pitch_joint_dwell_turn import JointController, ROOT, casepath, pitch, read, write
from pitch_return_pulse import FLIGHT_FILES, digest


SPEC = ROOT / "configs/pitch_preposition_throttle.json"


def weight(t, edges):
    start, full, release, end = edges
    if t <= start or t >= end:
        return 0.
    fraction = min((t - start) / (full - start), 1., (end - t) / (end - release))
    return 0.5 * (1 - np.cos(np.pi * fraction))


class PrepositionController(JointController):
    def command(self, t, x):
        law = self.p.plan["preposition_throttle"]
        self.mix = weight(t, law["transition_times_s"])
        self.measured_sine = np.sin(x[18])
        driver, angle, log = super().command(t, x)
        if self.mix > 0:
            log.update(preposition_weight=self.mix, baseline_direction_request_N=self.base_direction,
                       baseline_tail_target_N=self.base_thrust, variable_tail_target_N=self.variable_thrust)
        return driver, angle, log

    def pitch_tail_thrust(self, t, requested_fx):
        self.base_thrust = super().pitch_tail_thrust(t, requested_fx)
        if self.mix == 0:
            return self.base_thrust
        law = self.p.plan["preposition_throttle"]
        previous = self.p.kt[4] * self.driver[4] ** 2
        penalty = law["regularization"]
        optimum = (self.measured_sine * requested_fx + penalty * previous) / (self.measured_sine**2 + penalty)
        self.variable_thrust = float(np.clip(optimum, law["minimum_thrust_N"], self.base_thrust))
        return (1 - self.mix) * self.base_thrust + self.mix * self.variable_thrust

    def pitch_tail_direction_request(self, t, x, requested_fx, tail):
        self.base_direction, preview = super().pitch_tail_direction_request(t, x, requested_fx, self.base_thrust)
        if self.mix == 0:
            return self.base_direction, preview
        limit = np.sin(np.deg2rad(self.p.servo["command_limit_deg"]))
        base_angle = np.arcsin(np.clip(self.base_direction / self.base_thrust, -limit, limit))
        target = np.deg2rad(self.p.plan["preposition_throttle"]["target_deg"])
        # Inherited allocator expresses its hinge command as T*sin(angle).
        angle = (1 - self.mix) * base_angle + self.mix * target
        return float(tail * np.sin(angle)), preview


def fly(ref, out, law, dt, controller_class=PrepositionController, law_key="preposition_throttle"):
    physical = read(ref / "case_plan.json")
    controller = {**read(ref / "controller_plan.json"), law_key: law}
    forecast = pitch.VectorPlant(controller, "C", False)

    def make_controller(plant):
        if plant.servo != read(ref / "vehicle.json")["servo"] or plant.servo is forecast.servo:
            raise ValueError("Physical/forecast servo pairing differs")
        return controller_class(forecast)

    with pitch.installed(), (out.parent / (out.name + ".log")).open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = make_controller
        result = pitch.legacy.flight(physical, out, "C", dt, slow=False)
    write(out / "case_plan.json", physical)
    write(out / "controller_plan.json", controller)
    if read(ref / "vehicle.json") != read(out / "vehicle.json"):
        raise ValueError("Physical vehicle differs from its paired reference")
    return dict(reference=ref.relative_to(ROOT).as_posix(), dt_s=dt, completed=result["completed"],
                passed=result["task_passed"], failed_gates=[k for k, v in result["checks"].items() if not v],
                abort_reason=result["abort_reason"])


def main(spec_path=SPEC, controller_class=PrepositionController, law_key="preposition_throttle",
         extra_inputs=("runs/pitch_length_wrench_v1/summary.csv",)):
    spec = read(spec_path)
    ref = ROOT / spec["reference_run"]
    if read(ref / "manifest.json")["status"] != "completed":
        raise ValueError("Incomplete paired reference")
    old_hashes = read(ref / "input_hashes.json")
    for rel, expected in old_hashes.items():
        if rel.endswith(".py") and digest(ROOT / rel) != expected:
            raise ValueError(f"Reference source changed: {rel}")
    out = ROOT / "runs" / spec["study_id"]
    pairs = [(casepath(ref / speed, dt), dt) for speed in spec["speeds"] for dt in spec["steps_s"]]
    ctrl = read(pairs[0][0] / "controller_plan.json")
    if any(read(p / "controller_plan.json") != ctrl for p, dt in pairs):
        raise ValueError("Different forecast controllers in paired references")
    out.mkdir(exist_ok=False)
    pitch.archive(out, {**ctrl, "experiment": spec, law_key: spec["law"]})
    with ZipFile(out / "source_snapshot.zip", "a", ZIP_DEFLATED) as archive:
        archive.write(spec_path, spec_path.relative_to(ROOT).as_posix())
    inputs = [spec_path, ref / "manifest.json", ROOT / "requirements.lock.txt", Path(__file__).resolve()]
    inputs.extend(ROOT / path for path in extra_inputs)
    inputs.extend(p / file for p, dt in pairs for file in FLIGHT_FILES)
    hashes = read(out / "input_hashes.json")
    hashes.update({p.relative_to(ROOT).as_posix(): digest(p) for p in inputs})
    write(out / "input_hashes.json", hashes)
    manifest = dict(status="running", new_flights={}, python=sys.version,
                    packages={k: version(k) for k in ("numpy", "scipy", "matplotlib")},
                    reference_commit=spec["reference_commit"],
                    physics_commit=subprocess.check_output(["git", "rev-parse", "HEAD"],
                                                           cwd=ROOT / "quadcontrol_worktree", text=True).strip())
    write(out / "manifest.json", manifest)
    with ProcessPoolExecutor(max_workers=len(pairs)) as pool:
        jobs = {pool.submit(fly, p, out / p.name, spec["law"], dt, controller_class, law_key): p.name
                for p, dt in pairs}
        for job in as_completed(jobs):
            name = jobs[job]
            try:
                result = job.result()
            except Exception:
                (out / (name + ".error.txt")).write_text(traceback.format_exc(), encoding="utf-8")
                result = {"execution_error": True}
            manifest["new_flights"][name] = result
            write(out / "manifest.json", manifest)
            print(name, result, flush=True)
    manifest["status"] = ("execution_error" if any("execution_error" in v for v in manifest["new_flights"].values())
                          else "integrations_finished")
    write(out / "manifest.json", manifest)
    if manifest["status"] == "execution_error":
        raise RuntimeError("See retained case errors")


if __name__ == "__main__":
    main()
