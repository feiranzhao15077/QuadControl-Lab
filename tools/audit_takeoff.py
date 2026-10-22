"""Independent startup schedule and full-rate acceleration/contact replay."""

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from core.params import load_params
from core.state import QuadState
from navigation.forest import ROOT
from navigation.ground import CompliantGround


def audit(path):
    path = Path(path)
    m = json.loads(path.read_text())
    params = load_params(ROOT / "configs/quad_params.yaml")
    controls = [json.loads(s) for s in path.with_name("controls.jsonl").read_text().splitlines()]
    events = [json.loads(s) for s in path.with_name("events.jsonl").read_text().splitlines()]
    starts = [s for s in events if s["kind"] == "takeoff_startup"]
    scheduled = 0
    if starts:
        assert len(starts) == 1
        e = starts[0]
        duration = m["known_map_protocol"]["mission"]["takeoff_startup"]["duration_s"]
        assert duration == 2.0 and abs(e["climb_start_s"] - e["time_s"] - duration) < 1e-12
        corridor = next(s for s in events if s["kind"] == "mission_corridor")
        assert corridor["phase"] == "TAKEOFF" and corridor["accepted"]
        assert corridor["time_s"] == e["time_s"]
        for c in controls:
            if c["time_s"] < e["time_s"]:
                assert not c["armed"]
            elif c["time_s"] < e["climb_start_s"] - 1e-10:
                x = (c["time_s"] - e["time_s"]) / duration
                expected = (
                    params.body.mass_kg
                    * params.environment.gravity_mps2
                    * (10 * x**3 - 15 * x**4 + 6 * x**5)
                )
                assert c["armed"] and c["phase"] == "TAKEOFF"
                assert c["outer_cycle"] == 0 and c["thrust_owner"] == "TAKEOFF_STARTUP"
                assert c["inner_cycle"] is None and not c["inner_controller_active"]
                assert np.ptp(c["rotor_command_radps2"]) < 1e-9
                assert abs(c["thrust_N"] - expected) < 1e-12
                scheduled += 1
        assert scheduled == round(duration / m["protocol"]["dt_inner_s"])
        handover = next(c for c in controls if c["time_s"] >= e["climb_start_s"] - 1e-10)
        assert handover["thrust_owner"] == "POSITION" and handover["outer_cycle"] == 1
        assert handover["inner_cycle"] == 0 and handover["inner_controller_active"]
    elif m["status"] == "COMPLETED" and m.get("observed_navigation", {}).get("mission"):
        raise AssertionError("Completed observed mission has no startup evidence")

    # Same unilateral force law and original airborne definition; no height exclusion.
    ground = CompliantGround(m["protocol"]["ground"], params.body.mass_kg)
    initial = np.r_[
        m["scenario"]["initial_position_m"], [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    ]
    if m["scenario"]["start_on_ground"]:
        g = m["protocol"]["ground"]
        initial[2] = (
            g["height_m"]
            + g["leg_height_m"]
            - (params.body.mass_kg * params.environment.gravity_mps2 / g["total_stiffness_Npm"])
        )
    previous = QuadState.from_vector(initial)
    contact_before = bool(np.any(ground.contact(previous)[1] > 1e-6))
    ready_end = next((c["time_s"] for c in controls if c["armed"]), float("inf"))
    stop = m.get("disarmed_at_s")
    peak = 0.0
    peak_t = None
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with path.with_name("samples.csv").open() as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            current = QuadState.from_vector(np.array([float(row[k]) for k in fields]))
            contact = bool(np.any(ground.contact(current)[1] > 1e-6))
            if t >= ready_end and (stop is None or t < stop) and not contact and not contact_before:
                a = float(
                    np.linalg.norm(current.velocity_world_mps - previous.velocity_world_mps) / 0.001
                )
                if a > peak:
                    peak, peak_t = a, t
            previous, contact_before = current, contact
    if m["status"] == "COMPLETED":
        assert peak <= 0.5
        assert abs(peak - m["metrics"]["maximum_airborne_acceleration_mps2"]) < 1e-10
    result = {
        "status": "PASS",
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "startup_control_samples": scheduled,
        "maximum_airborne_acceleration_mps2": peak,
        "peak_time_s": peak_t,
        "force_based_airborne_definition_unchanged": True,
    }
    with path.with_name("takeoff-schedule-evidence.json").open("x") as output:
        json.dump(result, output, indent=2)
    return result
