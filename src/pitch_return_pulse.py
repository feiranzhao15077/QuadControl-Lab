"""Run one late direction pulse against four archived early-correction flights."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from importlib.metadata import version
import subprocess
import sys
import traceback
from zipfile import ZIP_DEFLATED, ZipFile

from pitch_joint_dwell_turn import JointController, audit, casepath, pitch, ROOT, read, write
from pitch_two_knot_additivity import digest


SPEC = ROOT / "configs/pitch_return_pulse.json"


def reference(spec, speed, dt):
    stem = ROOT / spec["reference_run"] / f"{spec['reference_prefix']}_{speed}"
    return casepath(stem, dt)


def prepare(spec, out):
    parent = ROOT / spec["reference_run"]
    record = read(parent / "manifest.json")
    if record["status"] != "completed" or not record["refinement_consistent"]:
        raise ValueError("Incomplete reference batch")
    for rel, expected in read(parent / "input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT / rel) != expected:
            raise ValueError(f"Reference implementation changed: {rel}")

    old = read(reference(spec, "nominal", spec["steps_s"][0]) / "controller_plan.json")
    early = spec["inherited_early_law"]
    pulse = spec["pulse"]
    if old["joint_dwell_turn"] != early or pulse["knots_s"][0] <= early["knots_s"][-1]:
        raise ValueError("Early correction differs or pulse overlaps the early law")
    controller = dict(old, joint_dwell_turn={
        key: early[key] + pulse[key] for key in ("knots_s", "correction_N")
    })
    inputs = {SPEC, parent / "manifest.json", parent / "refinement.json",
              parent / "input_hashes.json", ROOT / "requirements.lock.txt"}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            ref = reference(spec, speed, dt)
            previous = record["new_flights"][ref.name]
            if (not previous["complete"] or previous["speed"] != speed
                    or previous["dt_s"] != dt or read(ref / "controller_plan.json") != old):
                raise ValueError(f"Baseline conditions differ: {ref}")
            inputs.update(ref / f for f in ("case_plan.json", "controller_plan.json", "vehicle.json",
                                            "trajectory.npz", "actuators.npz", "controls.json", "summary.json"))
    pitch.archive(out, dict(controller, study_id=spec["study_id"], date=spec["date"],
                            experiment=spec, budget=spec["budget"]))
    with ZipFile(out / "source_snapshot.zip", "a", ZIP_DEFLATED) as archive:
        archive.write(SPEC, SPEC.relative_to(ROOT).as_posix())
    hashes = read(out / "input_hashes.json")
    hashes.update({p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(inputs)})
    write(out / "input_hashes.json", hashes)
    return controller


def fly(spec, out, controller, speed, dt):
    ref = reference(spec, speed, dt)
    path = casepath(out / speed, dt)
    physical = read(ref / "case_plan.json")
    reference_vehicle = read(ref / "vehicle.json")
    write(out / f"{path.name}_conditions.json", dict(
        reference=ref.relative_to(ROOT).as_posix(), physics_dt_s=dt,
        physical=physical, controller=controller))
    model = pitch.VectorPlant(controller, "C", False)

    def make_controller(plant):
        if plant.servo is model.servo or plant.servo != reference_vehicle["servo"]:
            raise ValueError("Physical and forecast servo pairing failed")
        return JointController(model)

    with pitch.installed(), (out / f"{path.name}.log").open("x", encoding="utf-8") as log, redirect_stdout(log):
        pitch.legacy.Controller = make_controller
        result = pitch.legacy.flight(physical, path, "C", dt, slow=False)
    write(path / "case_plan.json", physical)
    write(path / "controller_plan.json", controller)
    if read(path / "vehicle.json") != reference_vehicle:
        raise ValueError(f"Physical vehicle differs from reference: {path.name}")
    pulse = spec["pulse"]
    audit(ref, path, pulse["knots_s"], pulse["correction_N"][1:-1], dt)
    return dict(speed=speed, dt_s=dt, reference=ref.relative_to(ROOT).as_posix(),
                complete=result["completed"], passed=result["task_passed"],
                failed_gates=[k for k, v in result["checks"].items() if not v],
                peak_m=result["max_position_error_m"], abort_reason=result["abort_reason"])


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    out.mkdir(exist_ok=False)
    status = dict(status="preparing", reference_run=spec["reference_run"], new_flights={},
                  python=sys.version, packages={k: version(k) for k in ("numpy", "scipy", "matplotlib")})
    for key, folder in (("reference_commit", ROOT), ("physics_commit", ROOT / "quadcontrol_worktree")):
        status[key] = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=folder, text=True).strip()
    write(out / "manifest.json", status)
    try:
        controller = prepare(spec, out)
        status["status"] = "running"
        write(out / "manifest.json", status)
        with ProcessPoolExecutor(max_workers=4) as pool:
            jobs = {pool.submit(fly, spec, out, controller, speed, dt): casepath(out / speed, dt).name
                    for speed in spec["speeds"] for dt in spec["steps_s"]}
            for job in as_completed(jobs):
                name = jobs[job]
                try:
                    result = job.result()
                except Exception:
                    (out / f"{name}.error.txt").write_text(traceback.format_exc(), encoding="utf-8")
                    result = {"execution_error": f"{name}.error.txt"}
                status["new_flights"][name] = result
                write(out / "manifest.json", status)
                print(name, result, flush=True)
        if any("execution_error" in r for r in status["new_flights"].values()):
            raise RuntimeError("See the retained per-flight errors")
        status["status"] = "integrations_finished"
    except Exception:
        status["status"] = "execution_error"
        (out / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        write(out / "manifest.json", status)


if __name__ == "__main__":
    main()
