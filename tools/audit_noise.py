"""Replay every noisy packet, including rejection; audit committed partial flights."""

import csv
import hashlib
import json
import math
from itertools import zip_longest
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from estimation.navigation import AidedInertialEstimator
from navigation.noise_development import configuration
from navigation.world import Box, segment_box_distance
from tools.audit_acceptance import audit as complete_audit


def partial_physics(path, m, protocol, case):
    """Check committed intervals even if a measurement rejected the next step."""
    from core.params import load_params
    from navigation.forest import ROOT

    params = load_params(ROOT / "configs/quad_params.yaml")
    g = m["protocol"]["ground"]
    previous = np.array(m["scenario"]["initial_position_m"], dtype=float)
    previous[2] = (
        g["height_m"]
        + g["leg_height_m"]
        - params.body.mass_kg * params.environment.gravity_mps2 / g["total_stiffness_Npm"]
    )
    boxes = [Box.parse(b) for b in case["obstacles"]]
    digest = hashlib.sha256()
    count, minimum, maximum_speed = 0, math.inf, 0.0
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with path.with_name("samples.csv").open() as s, path.with_name("clearance.csv").open() as c:
        for sample, clearance in zip_longest(csv.DictReader(s), csv.DictReader(c)):
            assert sample is not None and clearance is not None
            count += 1
            assert int(sample["state_index"]) == count
            assert int(clearance["step_index"]) == count - 1
            assert abs(float(sample["sim_time_s"]) - count * 0.001) < 1e-10
            assert sample["observation_source"] == "ESTIMATED"
            vector = np.array([float(sample[k]) for k in fields])
            maximum_speed = max(maximum_speed, float(np.linalg.norm(vector[3:6])))
            digest.update(vector.tobytes())
            end = vector[:3]
            low, high = protocol["world_min_enu_m"], protocol["world_max_enu_m"]
            boundary = min(
                *(min(previous[a], end[a]) - low[a] for a in (0, 1)),
                *(high[a] - max(previous[a], end[a]) for a in range(3)),
            )
            bound = float(clearance["dense_curve_deviation_bound_m"])
            lower = min(boundary, *(segment_box_distance(previous, end, b) for b in boxes))
            lower -= protocol["body_envelope_radius_m"] + bound
            assert bound >= 0
            assert abs(lower - float(clearance["minimum_surface_clearance_lower_bound_m"])) < 1e-9
            assert lower >= 0.25 - 1e-12
            minimum = min(minimum, lower)
            previous = end
    assert count == m["sample_count"] == m["continuous_audit"]["interval_count"]
    assert digest.hexdigest() == m["state_sha256"]
    assert maximum_speed <= protocol["flight_gate_overrides"]["maximum_speed_mps"] + 1e-12
    assert (
        hashlib.sha256(path.with_name("samples.csv").read_bytes()).hexdigest()
        == m["samples_sha256"]
    )
    assert (
        m["continuous_audit"]["collision_count"]
        == m["continuous_audit"]["clearance_violations"]
        == 0
    )
    return {
        "full_rate_physical_states_verified": count,
        "minimum_surface_clearance_m": minimum if count else None,
        "maximum_speed_mps": maximum_speed,
        "scope": "COMMITTED_PARTIAL_FLIGHT_ONLY_NOT_COMPLETED_MISSION",
    }


def audit(path, case_id, *, bootstrap=False, takeoff=False, matching=False, guarded=False,
          forest=False):
    path = Path(path)
    m = json.loads(path.read_text())
    selected_configuration = configuration
    if bootstrap:
        from navigation.bootstrap_development import configuration as selected_configuration
    if takeoff:
        from navigation.takeoff_development import configuration as selected_configuration
    if matching:
        from navigation.covariance_development import configuration as selected_configuration
    if guarded:
        from navigation.guarded_covariance_development import configuration as selected_configuration
        matching = True
    if forest:
        from navigation.guarded_forest_development import configuration as selected_configuration
        matching = guarded = True

    _, row, protocol, case = selected_configuration(case_id)
    assert m["known_map_protocol"] == protocol
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert m["observation_source"] == "ESTIMATED"
    assert set(m["accepted_controller_sources"]) <= {"ESTIMATED"}
    cfg = protocol["measurement_noise"]
    assert m["estimated_protocol"]["measurement_noise"] == cfg
    if matching:
        expected_config = json.loads(
            (
                Path(__file__).resolve().parents[1]
                / "configs/autonomy/phase3_estimated_navigation.json"
            ).read_text()
        )["estimator"]
        if protocol["estimator_noise_matching"]["enabled"] and any(
            cfg[k] for k in ("position_std_m", "accel_density", "gyro_density")
        ):
            expected_config.update(
                position_fix_std_m=cfg["position_std_m"],
                initial_position_std_m=cfg["position_std_m"],
                accel_noise_density_mps2_sqrt_hz=cfg["accel_density"],
                gyro_noise_density_radps_sqrt_hz=cfg["gyro_density"],
                initial_velocity_std_mps=0.0,
                initial_attitude_std_rad=max(
                    cfg["accel_density"] / math.sqrt(0.005) / 9.80665,
                    expected_config["heading_fix_std_rad"],
                ),
                process_covariance_model="INTERVAL_AVERAGE_IMU_V1",
            )
        if guarded and expected_config.get("process_covariance_model"):
            expected_config.update(
                position_rejection_policy="BOUNDED_SINGLE_POSITION_REJECTION_V1",
                initial_position_budget_m=0.05,
            )
        if "delayed_position_fusion" in protocol:
            expected_config["delayed_position_fusion"] = protocol["delayed_position_fusion"]
        assert m["estimated_protocol"]["estimator"] == expected_config
    rngs = [
        np.random.Generator(np.random.PCG64(s))
        for s in np.random.SeedSequence(cfg["seed"]).spawn(3)
    ]
    estimator = AidedInertialEstimator(m["estimated_protocol"]["estimator"])
    delayed = "delayed_position_fusion" in protocol
    if delayed:
        from tools.delayed_position_reference import ReferenceDelayedEstimator

        estimator = ReferenceDelayedEstimator(m["estimated_protocol"]["estimator"])
    transport = transport_trace = None
    if "position_transport" in protocol:
        from tools.position_transport_reference import ReferenceTransport

        assert m["estimated_protocol"]["position_transport"] == protocol["position_transport"]
        transport = ReferenceTransport(protocol["position_transport"])
        transport_trace = path.with_name("position-transport.jsonl").open()
    accepted = path.with_name("estimation.jsonl").open()
    records, rejected, previous = 0, None, None
    prediction_only = []
    consecutive = 0
    last_accepted_position = 0.0
    with path.with_name("measurement-noise.jsonl").open() as trace:
        for line in trace:
            r = json.loads(line)
            records += 1
            dt = r["integrated_dt_s"]
            assert abs(r["time_s"] - (records - 1) * 0.005) < 1e-10
            assert (previous is None and dt == 0) or abs(r["time_s"] - previous - dt) < 1e-12
            previous = r["time_s"]
            width = dt or 0.005
            assert abs(r["sample_interval_s"] - width) < 1e-12
            for generator, key, density in zip(
                rngs[:2],
                ("gyro_error_radps", "accel_error_mps2"),
                ("gyro_density", "accel_density"),
                strict=True,
            ):
                expected = generator.standard_normal(3) * cfg[density] / math.sqrt(width)
                assert np.array_equal(expected, np.array(r[key]))
            p = r["packet"]
            if p["position"] is not None:
                expected = rngs[2].standard_normal(3) * cfg["position_std_m"]
                assert np.array_equal(expected, np.array(r["position_error_m"]))
            else:
                assert r["position_error_m"] is None
            packet = NavigationMeasurements(
                ImuMeasurement(r["time_s"], np.array(p["gyro"]), np.array(p["force"])),
                PositionFix(r["time_s"], np.array(p["position"]))
                if p["position"] is not None
                else None,
                HeadingFix(r["time_s"], p["heading"]) if p["heading"] is not None else None,
                dt,
                np.array(p["delta_velocity"]) if dt else None,
                np.array(p["delta_angle"]) if dt else None,
            )
            if transport is not None:
                packet, reconstructed = transport.apply(packet)
                assert json.loads(next(transport_trace)) == reconstructed
            assert rejected is None
            try:
                estimate = (
                    estimator.initialize(packet, stationary_prior=True)
                    if records == 1
                    else estimator.update(packet)
                )
            except Exception as error:
                rejected = {"time_s": r["time_s"], "reason": repr(error)}
                assert m["status"] == "FAILED" and repr(error) == m["reason"]
                continue
            logged = json.loads(next(accepted))
            assert logged["time_s"] == r["time_s"]
            assert np.array_equal(estimate.state.as_vector(), np.array(logged["estimate_state"]))
            assert logged["imu_gyro"] == p["gyro"] and logged["imu_specific_force"] == p["force"]
            assert logged["position_fix"] == (
                packet.position.position_enu_m.tolist() if packet.position else None
            )
            if transport is not None:
                assert logged["position_fix_time_s"] == (packet.position.time_s if packet.position else None)
                assert r["time_s"] - estimator.position_time <= 0.15 + 1e-12
            if matching:
                if delayed:
                    assert logged["delayed_position_fusion"] == estimator.fusion_record
                assert logged["innovation_records"] == estimator.innovation_records
                assert logged["covariance_diagonal"] == np.diag(estimator.covariance).tolist()
                for kind, item in logged["innovation_records"].items():
                    residual = np.array(item["residual"])
                    covariance = np.array(item["innovation_covariance"])
                    value = float(residual @ np.linalg.solve(covariance, residual))
                    assert abs(value - item["nis"]) < 1e-10
                    assert item["limit"] == expected_config[kind + "_nis_limit"]
                    assert item["accepted"] == (value <= item["limit"])
                    if kind == "position":
                        if item["accepted"]:
                            consecutive = 0
                            last_accepted_position = packet.position.time_s
                        else:
                            consecutive += 1
                            assert guarded and consecutive == 1
                            assert value <= 4 * item["limit"]
                            assert item["decision"] == "PREDICTION_ONLY"
                            prediction_only.append({"time_s": r["time_s"], "nis": value})
                        assert r["time_s"] - last_accepted_position <= 0.15 + 1e-12
                    else:
                        assert item["accepted"]
            truth = np.array(logged["truth_state_audit_only"])
            assert np.allclose(
                np.array(p["gyro"]) - r["gyro_error_radps"], truth[10:13], atol=1e-14
            )
            if p["position"] is not None:
                assert np.allclose(
                    np.array(p["position"]) - r["position_error_m"], truth[:3], atol=1e-14
                )
        assert next(accepted, None) is None
    accepted.close()
    if transport_trace is not None:
        assert next(transport_trace, None) is None
        transport_trace.close()
    assert records == m["estimator_sample_count"] + int(rejected is not None)
    physics = (
        complete_audit(
            path,
            row["id"],
            noise_case_id=case_id,
            bootstrap_development=bootstrap,
            takeoff_development=takeoff,
            covariance_development=matching,
            guarded_covariance=guarded,
            guarded_forest=forest,
        )
        if m["status"] == "COMPLETED"
        else partial_physics(path, m, protocol, case)
    )
    result = {
        "status": "PASS_EVIDENCE_AUDIT",
        "flight_status": m["status"],
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "noise_packets_reconstructed": records,
        "rejection_reproduced": rejected,
        "prediction_only_position_updates": prediction_only,
        "estimator_replayed_from_measurements": True,
        **({"position_transport_independently_replayed": True} if transport else {}),
        **({"delayed_fusion_independent_window_replayed": True} if delayed else {}),
        "physics": physics,
    }
    name = (
        "guarded-forest-noise-evidence-audit.json"
        if forest
        else "guarded-covariance-noise-evidence-audit.json"
        if guarded
        else "covariance-noise-evidence-audit.json"
        if matching
        else "takeoff-noise-evidence-audit.json"
        if takeoff
        else "bootstrap-noise-evidence-audit.json"
        if bootstrap
        else "noise-evidence-audit.json"
    )
    with path.with_name(name).open("x") as output:
        json.dump(result, output, indent=2)
    return result
