"""Run one configured return pulse against four archived early-correction flights."""
import argparse
import hashlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from importlib.metadata import version
from math import isclose
from pathlib import Path
import subprocess
import sys
import traceback
from zipfile import ZIP_DEFLATED, ZipFile

from pitch_joint_dwell_turn import JointController, audit, casepath, pitch, ROOT, read, write
from pitch_two_knot_additivity import digest


SPEC = ROOT / "configs/pitch_return_pulse.json"
FLIGHT_FILES = ("case_plan.json", "controller_plan.json", "vehicle.json",
                "trajectory.npz", "actuators.npz", "controls.json", "summary.json")


def reference(spec, speed, dt):
    label = "_".join(filter(None, (spec["reference_prefix"], speed)))
    stem = ROOT / spec["reference_run"] / label
    return casepath(stem, dt)


def timing_reference_inputs(spec, controller):
    """Verify the paired earlier pulse before starting a timing-only comparison."""
    parent = ROOT / spec["timing_reference_run"]
    record = read(parent / "manifest.json")
    prior = read(parent / "plan.json")["experiment"]
    if record["status"] != "completed" or not record["refinement_consistent"]:
        raise ValueError("Earlier pulse batch is incomplete")
    for key in ("reference_run", "reference_prefix", "speeds", "steps_s", "inherited_early_law"):
        if prior[key] != spec[key]:
            raise ValueError(f"Earlier pulse pairing differs: {key}")
    current, earlier = spec["pulse"], prior["pulse"]
    if current["correction_N"] != earlier["correction_N"] or not all(
        isclose(new - old, spec["pulse_delay_s"], rel_tol=0., abs_tol=1e-12)
        for new, old in zip(current["knots_s"], earlier["knots_s"], strict=True)
    ):
        raise ValueError("Pulse shape or time shift differs")
    expected = dict(controller, joint_dwell_turn={
        k: spec["inherited_early_law"][k] + earlier[k] for k in ("knots_s", "correction_N")
    })
    files = {parent / f for f in ("plan.json", "manifest.json", "refinement.json", "input_hashes.json")}
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            path = casepath(parent / speed, dt)
            base = reference(spec, speed, dt)
            if (not record["new_flights"][path.name]["complete"]
                    or read(path / "controller_plan.json") != expected
                    or read(path / "case_plan.json") != read(base / "case_plan.json")
                    or read(path / "vehicle.json") != read(base / "vehicle.json")):
                raise ValueError(f"Unmatched earlier pulse: {path}")
            files.update(path / f for f in FLIGHT_FILES)
    return files


def prepare(spec, out, spec_path=SPEC):
    parent = ROOT / spec["reference_run"]
    record = read(parent / "manifest.json")
    if record["status"] != "completed" or not record["refinement_consistent"]:
        raise ValueError("Incomplete reference batch")
    driver = Path(__file__).resolve().relative_to(ROOT).as_posix()
    for rel, expected in read(parent / "input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT / rel) != expected:
            if rel == driver:
                # The batch driver may gain new protocols. The frozen copy identifies
                # the orchestration of the reference; plant and controller files must match.
                with ZipFile(parent / "source_snapshot.zip") as bundle:
                    if hashlib.sha256(bundle.read(rel)).hexdigest() == expected:
                        continue
            raise ValueError(f"Reference implementation changed: {rel}")

    old = read(reference(spec, "nominal", spec["steps_s"][0]) / "controller_plan.json")
    early = spec["inherited_early_law"]
    pulse = spec["pulse"]
    if old["joint_dwell_turn"] != early:
        raise ValueError("Inherited correction differs from paired controller")
    if pulse["knots_s"][0] > early["knots_s"][-1]:
        law = {key: early[key] + pulse[key] for key in ("knots_s", "correction_N")}
    else:
        start, peak, end = pulse["knots_s"]
        first, amplitude, last = pulse["correction_N"]
        i = early["knots_s"].index(start) + 1
        knots, forces = early["knots_s"], early["correction_N"]
        if not (start < peak < end and i < len(knots) and knots[i] == end
                and forces[i-1] == forces[i] and first == last == 0):
            raise ValueError("Embedded pulse requires one flat interval and zero endpoints")
        law = dict(knots_s=knots[:i] + [peak] + knots[i:],
                   correction_N=forces[:i] + [forces[i] + amplitude] + forces[i:])
    controller = dict(old, joint_dwell_turn=law)
    inputs = {spec_path, parent / "manifest.json", parent / "refinement.json",
              parent / "input_hashes.json", ROOT / "requirements.lock.txt"}
    if "timing_reference_run" in spec:
        inputs.update(timing_reference_inputs(spec, old))
    for speed in spec["speeds"]:
        for dt in spec["steps_s"]:
            ref = reference(spec, speed, dt)
            previous = record["new_flights"][ref.name]
            if (not previous["complete"] or previous["speed"] != speed
                    or previous["dt_s"] != dt or read(ref / "controller_plan.json") != old):
                raise ValueError(f"Baseline conditions differ: {ref}")
            inputs.update(ref / f for f in FLIGHT_FILES)
    pitch.archive(out, dict(controller, study_id=spec["study_id"], date=spec["date"],
                            experiment=spec, budget=spec["budget"]))
    with ZipFile(out / "source_snapshot.zip", "a", ZIP_DEFLATED) as archive:
        archive.write(spec_path, spec_path.relative_to(ROOT).as_posix())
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


def main(spec_path=SPEC):
    spec_path = spec_path.resolve()
    spec = read(spec_path)
    out = ROOT / "runs" / spec["study_id"]
    out.mkdir(exist_ok=False)
    status = dict(status="preparing", reference_run=spec["reference_run"], new_flights={},
                  python=sys.version, packages={k: version(k) for k in ("numpy", "scipy", "matplotlib")})
    if "timing_reference_run" in spec:
        status["timing_reference_run"] = spec["timing_reference_run"]
    for key, folder in (("reference_commit", ROOT), ("physics_commit", ROOT / "quadcontrol_worktree")):
        status[key] = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=folder, text=True).strip()
    write(out / "manifest.json", status)
    try:
        controller = prepare(spec, out, spec_path)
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, nargs="?", default=SPEC)
    main(parser.parse_args().config)
