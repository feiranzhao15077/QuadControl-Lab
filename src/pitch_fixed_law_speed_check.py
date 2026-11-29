"""Run the frozen two-reversal controller at two previously untested plant speeds."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from importlib.metadata import version
from pathlib import Path
import subprocess
import sys
import traceback
from zipfile import ZIP_DEFLATED, ZipFile

from pitch_prepeak_thrust_dip import PrepeakThrustController
from pitch_return_pulse import FLIGHT_FILES, ROOT, casepath, digest, pitch, read, write
from pitch_servo_mismatch import RATES, at_speed


SPEC = ROOT / "configs/pitch_fixed_law_speed_check.json"


def fly(out, ref, name, scale, dt):
    source = casepath(ref / "nominal", dt)
    template = read(source / "case_plan.json")
    controller = read(source / "controller_plan.json")
    vehicle = read(source / "vehicle.json")
    physical = at_speed(template, vehicle["servo"], scale)
    if dict(physical, servo=vehicle["servo"]) != template:
        raise ValueError("A non-servo part of the physical plan differs")
    model = pitch.VectorPlant(controller, "C", False)
    path = casepath(out / name, dt)

    def make_controller(plant):
        if (plant.servo != physical["servo"] or model.servo != vehicle["servo"]
                or model.servo is plant.servo):
            raise ValueError("Physical or forecast rate mismatch")
        return PrepeakThrustController(model)

    with pitch.installed(), (out / (path.name + ".log")).open("x", encoding="utf8") as log, redirect_stdout(log):
        pitch.legacy.Controller = make_controller
        try:
            result = pitch.legacy.flight(physical, path, "C", dt, slow=False)
        finally:
            if path.is_dir():
                write(path / "case_plan.json", physical)
                write(path / "controller_plan.json", controller)
    if read(path / "vehicle.json") != dict(vehicle, servo=physical["servo"]):
        raise ValueError("Vehicle changed outside the specified rate settings")
    if digest(path / "controller_plan.json") != digest(source / "controller_plan.json"):
        raise ValueError("Controller plan bytes differ from the reference")
    return dict(physical_rate_fraction=scale, physics_dt_s=dt, completed=result["completed"],
                passed=result["task_passed"], failed_gates=[k for k, v in result["checks"].items() if not v],
                abort_reason=result["abort_reason"])


def main():
    spec = read(SPEC)
    out = ROOT / "runs" / spec["study_id"]
    ref = ROOT / spec["reference_run"]
    parent = read(ref / "manifest.json")
    if not (parent["status"] == "completed" and parent["full_acceptance"] and parent["refinement_consistent"]):
        raise ValueError("Reference batch is incomplete")
    for rel, expected in read(ref / "input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT / rel) != expected:
            raise ValueError(f"Frozen source differs: {rel}")
    ctrl = read(casepath(ref / "nominal", spec["steps_s"][0]) / "controller_plan.json")
    if [ctrl["servo"][k] for k in RATES] != [60., 100.]:
        raise ValueError("Unexpected forecast speeds")
    used = []
    for speed, fraction in spec["archived_scales"].items():
        for dt in spec["steps_s"]:
            path = casepath(ref / speed, dt)
            if (read(path / "controller_plan.json") != ctrl or
                    any(read(path / "vehicle.json")["servo"][k] != fraction*ctrl["servo"][k] for k in RATES)):
                raise ValueError(f"Unexpected archived pairing: {path.name}")
            used.append(path)
    out.mkdir(exist_ok=False)
    pitch.archive(out, dict(ctrl, experiment=spec, study_id=spec["study_id"], date=spec["date"]))
    with ZipFile(out / "source_snapshot.zip", "a", ZIP_DEFLATED) as z:
        z.write(SPEC, SPEC.relative_to(ROOT).as_posix())
    files = [SPEC, Path(__file__).resolve(), ref/"manifest.json", ref/"input_hashes.json", ROOT/"requirements.lock.txt"]
    files.extend(p / name for p in used for name in FLIGHT_FILES)
    hashes = read(out / "input_hashes.json")
    hashes.update({p.relative_to(ROOT).as_posix(): digest(p) for p in files})
    write(out / "input_hashes.json", hashes)
    manifest = dict(status="running", reference_commit=spec["reference_commit"],
                    physics_commit=subprocess.check_output(["git","rev-parse","HEAD"], cwd=ROOT/"quadcontrol_worktree", text=True).strip(),
                    python=sys.version, packages={k: version(k) for k in ("numpy", "scipy", "matplotlib")},
                    reused=[p.relative_to(ROOT).as_posix() for p in used], new_flights={})
    write(out / "manifest.json", manifest)
    with ProcessPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(fly, out, ref, name, scale, dt): casepath(out/name, dt).name
                for name, scale in spec["new_scales"].items() for dt in spec["steps_s"]}
        for job in as_completed(jobs):
            key = jobs[job]
            try:
                record = job.result()
            except Exception:
                (out / (key + ".error.txt")).write_text(traceback.format_exc(), encoding="utf8")
                record = {"execution_error": True}
            manifest["new_flights"][key] = record
            write(out / "manifest.json", manifest)
            print(key, record, flush=True)
    status = "execution_error" if any("execution_error" in r for r in manifest["new_flights"].values()) else "integrations_finished"
    manifest["status"] = status
    write(out / "manifest.json", manifest)
    if status == "execution_error":
        raise RuntimeError("See retained case errors")


if __name__ == "__main__":
    main()
