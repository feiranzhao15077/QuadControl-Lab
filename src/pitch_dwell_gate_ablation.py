"""Test return arming on a longer middle dwell, using the same thrust law in both arms."""
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import redirect_stdout
from copy import deepcopy
from importlib.metadata import version
import sys
import traceback
from zipfile import ZIP_DEFLATED, ZipFile

from pitch_prepeak_thrust_dip import PrepeakThrustController
from pitch_return_pulse import ROOT, casepath, digest, pitch, read, write


SPEC = ROOT / "configs/pitch_dwell_gate_ablation.json"


class ContinuousReturn(PrepeakThrustController):
    def pitch_tail_thrust(self, t, requested_fx):
        start, end = self.p.plan["return_throttle"]["eligible_s"]
        if self.trigger_s is None and start <= t < end:
            self.trigger_s = t
        return super().pitch_tail_thrust(t, requested_fx)


def retime(template, spec):
    plan = deepcopy(template)
    seq = plan["sequence"]
    dwell_start = seq["reversals_s"][0][1]
    dwell_end = seq["reversals_s"][1][0]
    old = spec["old_dwell_s"]
    new = spec["new_dwell_s"]
    if dwell_end - dwell_start != old or seq["dwell_s"] != old:
        raise ValueError("Unexpected source timing")

    def mapped(t):
        if t <= dwell_start:
            return t
        if t < dwell_end:
            return round(dwell_start + (t-dwell_start)*new/old, 10)
        return round(t+new-old, 10)

    study = plan["pitch_study"]
    study["pitch_knots_s_deg"] = [[mapped(t), a] for t, a in study["pitch_knots_s_deg"]]
    study["pitch_window_s"] = list(map(mapped, study["pitch_window_s"]))
    seq["reference_knots_s_deg"] = deepcopy(study["pitch_knots_s_deg"])
    seq["reversals_s"] = [list(map(mapped, bounds)) for bounds in seq["reversals_s"]]
    seq["dwell_s"] = new
    for k in ("end_s", "spindown_start_s", "spindown_end_s"):
        plan["task"][k] = mapped(plan["task"][k])
    for section, field in (("joint_dwell_turn","knots_s"), ("return_throttle","eligible_s"),
                           ("prepeak_thrust_dip","window_s")):
        if section in plan:
            plan[section][field] = list(map(mapped, plan[section][field]))
    return plan


def fly(spec, source, out, policy, speed, dt):
    original = casepath(source/speed, dt)
    physical = retime(read(original/"case_plan.json"), spec)
    controller = retime(read(original/"controller_plan.json"), spec)
    forecast = pitch.VectorPlant(controller, "C", False)
    vehicle = read(original/"vehicle.json")
    path = casepath(out/f"{policy}_{speed}", dt)

    def build(plant):
        if plant.servo != vehicle["servo"] or forecast.servo is plant.servo:
            raise ValueError("Physical and forecast models not matched")
        klass = {"continuous": ContinuousReturn, "gated": PrepeakThrustController}[policy]
        return klass(forecast)

    with pitch.installed(), (out/(path.name+".log")).open("x", encoding="utf8") as log, redirect_stdout(log):
        pitch.legacy.Controller = build
        try:
            summary = pitch.legacy.flight(physical, path, "C", dt, slow=False)
        finally:
            if path.is_dir():
                write(path/"case_plan.json", physical)
                write(path/"controller_plan.json", controller)
    if read(path/"vehicle.json") != vehicle:
        raise ValueError("Vehicle and historical configuration differ")
    return dict(policy=policy, speed=speed, step_s=dt, completed=summary["completed"], passed=summary["task_passed"],
                failed_gates=[k for k,v in summary["checks"].items() if not v], abort_reason=summary["abort_reason"])


def main():
    spec = read(SPEC)
    source = ROOT/spec["source_run"]
    anchor = read(source/"manifest.json")
    if anchor["status"] != "completed" or not anchor["full_acceptance"]:
        raise ValueError("Frozen controller source is incomplete")
    for rel, expected in read(source/"input_hashes.json").items():
        if rel.endswith(".py") and digest(ROOT/rel) != expected:
            raise ValueError(f"Changed source: {rel}")
    out = ROOT/"runs"/spec["study_id"]
    first = casepath(source/spec["speeds"][0], spec["steps_s"][0])
    ctrl = read(first/"controller_plan.json")
    cases = [casepath(source/s, dt) for s in spec["speeds"] for dt in spec["steps_s"]]
    if any(read(p/"controller_plan.json") != ctrl for p in cases):
        raise ValueError("Archived controller plans differ")
    out.mkdir(exist_ok=False)
    pitch.archive(out, dict(retime(ctrl,spec), experiment=spec, study_id=spec["study_id"], date=spec["date"]))
    with ZipFile(out/"source_snapshot.zip","a",ZIP_DEFLATED) as archive:
        archive.write(SPEC,SPEC.relative_to(ROOT).as_posix())
    hashes = read(out/"input_hashes.json")
    inputs = [SPEC, source/"manifest.json", source/"input_hashes.json", ROOT/"requirements.lock.txt"]
    inputs.extend(p/f for p in cases for f in ("case_plan.json","controller_plan.json","vehicle.json"))
    hashes.update({p.relative_to(ROOT).as_posix():digest(p) for p in inputs})
    write(out/"input_hashes.json",hashes)
    status = dict(status="running", reference_commit=spec["reference_commit"], physics_commit=anchor["physics_commit"],
                  python=sys.version, packages={k:version(k) for k in ("numpy","scipy","matplotlib")}, new_flights={})
    write(out/"manifest.json",status)
    with ProcessPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(fly,spec,source,out,p,s,dt):casepath(out/f"{p}_{s}",dt).name
                for dt in spec["steps_s"] for s in spec["speeds"] for p in spec["policies"]}
        for job in as_completed(jobs):
            label = jobs[job]
            try:
                result = job.result()
            except Exception:
                (out/(label+".error.txt")).write_text(traceback.format_exc(), encoding="utf8")
                result = {"execution_error": True}
            status["new_flights"][label] = result
            write(out/"manifest.json",status)
            print(label, result, flush=True)
    failed = any(x.get("execution_error") for x in status["new_flights"].values())
    status["status"] = "execution_error" if failed else "integrations_finished"
    write(out/"manifest.json",status)
    if failed:
        raise RuntimeError("See retained case errors")


if __name__ == "__main__":
    main()
