"""Truth navigation composition of the existing formal plant and controllers."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import time
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.position import (
    CompositionConfig,
    HorizontalChannelConfig,
    PositionController,
    VerticalChannelConfig,
)
from controllers.rate import RateController
from controllers.reference import AllocationFeedback
from core.contracts import ControllerObservation, ObservationSource
from core.contracts.observation_adapter import ObservationAdapter
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationResult, Wrench, allocate, rotor_positions_body_m
from core.motor import hover_rotor_speed_squared_radps2
from core.params import load_params
from core.state import QuadState, rotation_from_quaternion
from navigation.ground import CompliantGround
from navigation.reference import ReferencePlan
from simulation.dynamics import RigidBodyDynamics
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from visualization.journal import RunJournal
from visualization.protocol import PoseSample

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "configs/autonomy/phase2_truth_navigation.json"

if TYPE_CHECKING:
    from navigation.known_map import KnownMapMission


def configuration(scenario_id: str) -> tuple[dict, dict]:
    protocol = json.loads(PROTOCOL.read_text())
    scenario = next((row for row in protocol["scenarios"] if row["id"] == scenario_id), None)
    if scenario is None:
        raise ValueError(f"Unknown frozen scenario: {scenario_id}")
    return protocol, scenario


def run_scenario(
    scenario_id: str,
    *,
    output_root: Path | None = None,
    on_sample: Callable[[PoseSample], None] | None = None,
    dt_override: float | None = None,
    duration_override: float | None = None,
    estimated: bool = False,
    fault: str | None = None,
    mission: KnownMapMission | None = None,
    measurement_noise: dict | None = None,
) -> dict:
    protocol, scenario = configuration("hover_offset" if mission else scenario_id)
    if mission:
        if fault is not None or dt_override is not None or duration_override is not None:
            raise ValueError("Known-map acceptance requires its frozen nominal time path")
        scenario = mission.scenario
        protocol = {
            **protocol,
            "gates": {**protocol["gates"], **mission.protocol["flight_gate_overrides"]},
            "reference_limits": {
                **protocol["reference_limits"],
                **mission.protocol.get("reference_limit_overrides", {}),
            },
        }
        if "horizontal_tracking_gains" in mission.protocol:
            gains = mission.protocol["horizontal_tracking_gains"]
            protocol["outer"] = {**protocol["outer"], "horizontal_kp": gains["kp"],
                                 "horizontal_kd": gains["kd"]}
    estimated_protocol = None
    if estimated:
        estimated_protocol = json.loads(
            (ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text()
        )
        if (
            hashlib.sha256(PROTOCOL.read_bytes()).hexdigest()
            != estimated_protocol["base_protocol_sha256"]
        ):
            raise ValueError("Phase 3 base protocol hash mismatch")
    elif fault is not None:
        raise ValueError("Sensor faults require estimated navigation")
    if measurement_noise is not None:
        if not estimated or fault is not None:
            raise ValueError(
                "Noise development requires estimated navigation without fault injection"
            )
        from navigation.measurement_noise import WhiteMeasurementNoise

        WhiteMeasurementNoise(measurement_noise, estimated_protocol["imu_dt_s"])
        estimated_protocol.update(
            measurement_noise=dict(measurement_noise),
            experiment_kind="WHITE_SENSOR_NOISE_DEVELOPMENT_NOT_G7",
            sensor_assumptions=(
                "WHITE_NOISY_IMU_AND_LOCAL_POSITION; IDEAL_HEADING; KNOWN_ZERO_BIASES"
            ),
        )
    if mission and "estimator_noise_matching" in mission.protocol:
        if not estimated or measurement_noise is None:
            raise ValueError("Estimator matching requires declared noisy measurements")
        from navigation.covariance_matching import matched_estimator

        if mission.protocol["estimator_noise_matching"]["enabled"]:
            estimated_protocol["estimator"] = matched_estimator(
                estimated_protocol["estimator"],
                measurement_noise,
                imu_dt_s=estimated_protocol["imu_dt_s"],
            )
        estimated_protocol["noise_matching"] = mission.protocol["estimator_noise_matching"]
        if mission.protocol.get("guarded_covariance") and estimated_protocol["estimator"].get(
            "process_covariance_model"
        ):
            settings = mission.protocol["guarded_covariance"]
            estimated_protocol["estimator"].update(
                position_rejection_policy=settings["policy"],
                initial_position_budget_m=settings["initial_position_budget_m"],
            )
    if mission and "position_transport" in mission.protocol:
        if not estimated or measurement_noise is None or fault is not None:
            raise ValueError("Position transport requires the declared noisy estimated path")
        from navigation.position_transport import PositionTransport

        PositionTransport(mission.protocol["position_transport"], estimated_protocol["imu_dt_s"])
        estimated_protocol["position_transport"] = dict(mission.protocol["position_transport"])
        estimated_protocol["experiment_kind"] = "POSITION_TRANSPORT_CHARACTERIZATION_NOT_G7"
    if mission and "delayed_position_fusion" in mission.protocol:
        if not estimated or "position_transport" not in estimated_protocol:
            raise ValueError("Delayed fusion requires the declared position transport path")
        from estimation.navigation.delayed import validate_delay_config

        validate_delay_config(mission.protocol["delayed_position_fusion"])
        estimated_protocol["estimator"]["delayed_position_fusion"] = dict(
            mission.protocol["delayed_position_fusion"]
        )
        estimated_protocol["experiment_kind"] = "BOUNDED_DELAYED_POSITION_FUSION_NOT_G7"
    if mission and "position_recovery" in mission.protocol:
        if not estimated or "delayed_position_fusion" not in mission.protocol:
            raise ValueError("Position recovery requires the explicit delayed-fusion path")
        estimated_protocol["position_recovery"] = dict(mission.protocol["position_recovery"])
        estimated_protocol["experiment_kind"] = "BACKUP_POSITION_STOP_DEVELOPMENT_NOT_G7"
    if mission and "heading_perturbation" in mission.protocol:
        if not estimated or measurement_noise is None or fault is not None:
            raise ValueError("Heading perturbation requires declared noisy estimated sensing")
        from navigation.heading_perturbation import HeadingPerturbation

        HeadingPerturbation(mission.protocol["heading_perturbation"])
        estimated_protocol["heading_perturbation"] = dict(mission.protocol["heading_perturbation"])
        estimated_protocol["experiment_kind"] = "HEADING_NOISE_FIXED_BIAS_DEVELOPMENT_NOT_G7"
        estimated_protocol["sensor_assumptions"] = (
            "WHITE_NOISY_IMU_AND_LOCAL_POSITION; SHARED_PERTURBED_HEADING_FIX; "
            "DECLARED_UNESTIMATED_HEADING_FIX_BIAS; KNOWN_ZERO_IMU_BIASES"
        )
    if mission and "heading_bias_application" in mission.protocol:
        if not estimated or measurement_noise is None or fault is not None:
            raise ValueError("Calibrated heading requires declared noisy estimated sensing")
        if "position_recovery" in mission.protocol or "delayed_position_fusion" in mission.protocol:
            raise ValueError("Calibrated heading with delayed fusion/recovery is unsupported")
        estimated_protocol["heading_bias_application"] = dict(
            mission.protocol["heading_bias_application"]
        )
        estimated_protocol["experiment_kind"] = "PRIOR_HEADING_CONSIDER_DEVELOPMENT_NOT_G7"
        estimated_protocol["sensor_assumptions"] = (
            "WHITE_NOISY_IMU_AND_LOCAL_POSITION; RAW_SCALAR_HEADING_FIX; "
            "INDEPENDENT_PRIOR_SHARED_HEADING_BIAS_UNCERTAINTY; KNOWN_ZERO_IMU_BIASES"
        )
    if mission and "heading_source" in mission.protocol:
        if not estimated or "heading_bias_application" not in mission.protocol:
            raise ValueError("Heading source metadata requires explicit calibrated sensing")
        from navigation.heading_source import SimulatedHeadingSource

        SimulatedHeadingSource(mission.protocol["heading_source"])
        estimated_protocol["heading_source"] = dict(mission.protocol["heading_source"])
    if mission and "heading_shadow" in mission.protocol:
        from navigation.heading_bias_application import BOUND_MODEL
        from navigation.heading_shadow import validate_shadow

        if mission.protocol.get("heading_bias_application", {}).get("model") != BOUND_MODEL:
            raise ValueError("Heading shadow requires explicit epoch-bound primary sensing")
        settings = mission.protocol["heading_shadow"]
        validate_shadow(settings)
        if settings["monitor"]["primary_epoch"] != mission.protocol.get("heading_source", {}).get(
            "initial_epoch"
        ):
            raise ValueError("Heading shadow primary source mismatch")
        if settings["sensor"]["seed"] == mission.protocol["heading_perturbation"]["seed"]:
            raise ValueError("Independent heading sources must declare separate RNG streams")
        estimated_protocol["heading_shadow"] = settings
    params = load_params(ROOT / "configs/quad_params.yaml")
    dt = protocol["dt_physics_s"] if dt_override is None else dt_override
    inner_dt, outer_dt = protocol["dt_inner_s"], protocol["dt_outer_s"]
    outer_stride = round(outer_dt / dt)
    if not math.isclose(outer_stride * dt, outer_dt, abs_tol=1e-12):
        raise ValueError("Outer period must be an integer multiple of physics period")
    plant_execution = mission.protocol.get("plant_execution", "STAGE_WRENCH_V1") \
        if mission else "STAGE_WRENCH_V1"
    if plant_execution not in {
        "STAGE_WRENCH_V1", "PREPARED_HELD_ROTOR_WRENCH_V1", "COMPACT_STAGE_STATE_V2",
        "SHARED_RK_STAGE_V3",
    }:
        raise ValueError(f"Unknown plant execution: {plant_execution}")
    share_rk_stage = plant_execution == "SHARED_RK_STAGE_V3"
    ground = CompliantGround(protocol["ground"], params.body.mass_kg, cache_airborne=share_rk_stage)
    ground_execution = mission.protocol.get("ground_attitude_execution") if mission else None
    if ground_execution is not None:
        from navigation.unit_attitude_ground import MODEL as GROUND_MODEL, UnitAttitudeGround

        if ground_execution != GROUND_MODEL or not estimated or not share_rk_stage:
            raise ValueError("Unsupported ground attitude execution")
        ground = UnitAttitudeGround(protocol["ground"], params.body.mass_kg, cache_airborne=True)
    initial_p = np.array(scenario["initial_position_m"], dtype=float)
    if scenario["start_on_ground"]:
        initial_p[2] = (
            protocol["ground"]["height_m"]
            + protocol["ground"]["leg_height_m"]
            - params.body.mass_kg
            * params.environment.gravity_mps2
            / protocol["ground"]["total_stiffness_Npm"]
        )
    initial = QuadState(
        position_world_m=initial_p,
        velocity_world_mps=np.array(scenario["initial_velocity_mps"]),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    plan = (
        mission.reference(initial_p, protocol)
        if mission
        else ReferencePlan(scenario, protocol, initial_p)
    )
    duration = plan.time if duration_override is None else duration_override
    spec = SimulationSpec(
        dt_physics_s=dt,
        dt_control_s=inner_dt,
        dt_sensor_s=estimated_protocol["imu_dt_s"] if estimated else inner_dt,
        duration_s=duration,
    )
    outer_config = protocol["outer"]
    outer = PositionController(
        vertical_config=VerticalChannelConfig(
            kp=outer_config["vertical_kp"],
            kd=outer_config["vertical_kd"],
            ratio_ki=outer_config["integral_ratio"],
            a_max_up_mps2=outer_config["vertical_acceleration_limit_mps2"],
            ratio_max_down=outer_config["vertical_acceleration_limit_mps2"]
            / params.environment.gravity_mps2,
            integral_limit_m_s=outer_config["integral_limit_m_s"],
        ),
        horizontal_config=HorizontalChannelConfig(
            kp=outer_config["horizontal_kp"],
            kd=outer_config["horizontal_kd"],
            ratio_ki=outer_config["integral_ratio"],
            integral_limit_m_s=outer_config["integral_limit_m_s"],
        ),
        composition=CompositionConfig(
            mass_kg=params.body.mass_kg,
            gravity_mps2=params.environment.gravity_mps2,
            theta_max_rad=np.deg2rad(outer_config["tilt_limit_deg"]),
        ),
        dt_s=outer_dt,
        max_thrust_N=params.control.limits.max_thrust_N,
    )
    assert params.control.attitude is not None and params.control.rate is not None
    inner = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=inner_dt,
        ),
    )
    initial_speeds = np.full(
        params.frame.rotor_count,
        0 if scenario["start_on_ground"] else hover_rotor_speed_squared_radps2(params),
    )
    rigid_body = RigidBodyDynamics()
    state_imu_execution = mission.protocol.get("state_imu_execution") if mission else None
    if state_imu_execution is not None:
        from navigation.prepared_imu import MODEL as STATE_IMU_MODEL
        if state_imu_execution != STATE_IMU_MODEL or not share_rk_stage or not estimated:
            raise ValueError("Unsupported state/IMU execution")
    beam_execution = mission.protocol.get("beam_clip_execution") if mission else None
    if beam_execution is not None:
        from navigation.reused_beam import MODEL as BEAM_MODEL
        from navigation.reused_depth import ReusedScreenedDepth
        if (beam_execution != BEAM_MODEL or state_imu_execution is None
                or type(mission.depth_sensor) is not ReusedScreenedDepth
                or type(mission.front_camera.sensor) is not ReusedScreenedDepth):
            raise ValueError("Unsupported beam clipping execution")
    rigid_execution = mission.protocol.get("rigid_body_execution") if mission else None
    if rigid_execution is not None:
        from simulation.dynamics.prepared import MODEL as PREPARED_MODEL, PreparedRigidBodyDynamics
        if rigid_execution != PREPARED_MODEL:
            raise ValueError("Unknown rigid-body execution")
        rigid_body = PreparedRigidBodyDynamics(params)
    angular_execution = mission.protocol.get("angular_solve_execution") if mission else None
    if angular_execution is not None:
        from simulation.dynamics.admitted_inertia import MODEL as ANGULAR_MODEL, AdmittedInertiaDynamics
        if (angular_execution != ANGULAR_MODEL or rigid_execution is None
                or state_imu_execution is None or beam_execution is None):
            raise ValueError("Unsupported angular solve execution")
        rigid_body = AdmittedInertiaDynamics(params)
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=protocol["motor_tau_s"])),
        initial_rotor_state=RotorState.from_command(RotorCommand(initial_speeds)),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=rigid_body,
        environment=ground,
        prepared_rotor_wrench=plant_execution != "STAGE_WRENCH_V1",
        compact_stage_state=plant_execution in {"COMPACT_STAGE_STATE_V2", "SHARED_RK_STAGE_V3"},
        prepared_stage_state=state_imu_execution is not None,
    )
    run_id = ("estimated-nav-" if estimated else "truth-nav-") + uuid.uuid4().hex
    journal = RunJournal(
        root=ROOT,
        output_root=output_root
        or ROOT / ("results/autonomy/phase3" if estimated else "results/autonomy/phase2"),
        run_id=run_id,
        mode="ESTIMATED_NAVIGATION" if estimated else "TRUTH_NAVIGATION_BENCHMARK",
    )
    if rigid_execution is not None:
        journal.manifest["rigid_body_execution"] = rigid_execution
    if state_imu_execution is not None:
        journal.manifest["state_imu_execution"] = state_imu_execution
    if beam_execution is not None:
        journal.manifest["beam_clip_execution"] = beam_execution
    if angular_execution is not None:
        journal.manifest["angular_solve_execution"] = angular_execution
    if ground_execution is not None:
        journal.manifest["ground_attitude_execution"] = ground_execution
    journal.manifest.update(
        experiment_kind=estimated_protocol["experiment_kind"]
        if estimated
        else protocol["experiment_kind"],
        scenario=scenario,
        protocol=protocol,
        protocol_sha256=hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        dt_physics_s=dt,
        duration_s=duration,
        acceptance_eligible=duration_override is None,
        observation_source="ESTIMATED" if estimated else "IDEAL_BENCHMARK",
        navigation_source="AIDED_INERTIAL_ESTIMATION" if estimated else "TRUTH_NAVIGATION",
        physical_state_authority="FORMAL_PYTHON_PLANT",
    )
    clearance_stream = None
    online = bool(mission and getattr(mission, "online", False))
    full_mission = online and hasattr(mission, "coordinator")
    if mission:
        journal.manifest.update(
            known_map_protocol=mission.protocol,
            planning=mission.planning,
            world_sha256=mission.world_sha256,
            experiment_kind="KNOWN_MAP_STATIC_AVOIDANCE_DEVELOPMENT",
        )
        (journal.path / "world.json").write_text(mission.world_json, encoding="utf-8")
        clearance_stream = (journal.path / "clearance.csv").open("x", newline="", encoding="utf-8")
        clearance_writer = csv.writer(clearance_stream)
        clearance_writer.writerow(
            [
                "step_index",
                "minimum_surface_clearance_lower_bound_m",
                "dense_curve_deviation_bound_m",
            ]
        )
        if online:
            mission.open(journal.path, journal.event)
            journal.manifest["experiment_kind"] = "SENSOR_OBSERVED_MAP_NAVIGATION_DEVELOPMENT"
            journal.manifest["observed_map_protocol"] = mission.protocol
            if full_mission:
                journal.manifest["experiment_kind"] = "FULL_MISSION_DEVELOPMENT"
                journal.manifest["mission_protocol"] = mission.protocol
    trajectory_path = journal.path / "trajectory.csv"
    trajectory = trajectory_path.open("x", newline="", encoding="utf-8")
    writer = csv.writer(trajectory)
    writer.writerow(
        [
            "step_index",
            "state_time_s",
            *[f"position_{a}_world_m" for a in "xyz"],
            *[f"velocity_{a}_world_mps" for a in "xyz"],
            *[f"quaternion_{a}" for a in "wxyz"],
            *[f"angular_velocity_{a}_body_radps" for a in "xyz"],
            "observation_source",
            "scenario_id",
            "mission_state",
            *[f"reference_position_{a}_world_m" for a in "xyz"],
            *(["world_sha256"] if mission else []),
        ]
    )
    controls = (journal.path / "controls.jsonl").open("x", encoding="utf-8")
    estimated_stream = estimated_gate = None
    if estimated:
        from estimation.navigation.gate import EstimatedNavigationGate
        from navigation.sensing import EstimatedNavigationStream

        stream_type = EstimatedNavigationStream
        if state_imu_execution is not None:
            from navigation.prepared_imu import PreparedNavigationStream
            stream_type = PreparedNavigationStream
        estimated_stream = stream_type(
            plant=plant,
            environment=ground,
            protocol=estimated_protocol,
            params=params,
            journal=journal,
            fault=fault,
            share_rk_stage=share_rk_stage,
        )
        estimated_gate = EstimatedNavigationGate(
            estimated_protocol["estimator"]["maximum_observation_age_s"], journal.event
        )
        journal.manifest.update(
            estimated_protocol=estimated_protocol,
            estimated_protocol_sha256=hashlib.sha256(
                (ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_bytes()
            ).hexdigest(),
            injected_fault=fault,
        )
    feedback = None
    outer_command = None
    startup_active = False
    contact_dwell = 0.0
    disarmed_at = None
    completed_landing = False
    saturation_run = saturation_max = 0.0
    allocation_failures = 0
    errors: list[float] = []
    arrivals: list[list[tuple[float, float]]] = [[] for _ in plan.arrivals]
    maximums = {
        "speed": 0.0,
        "acceleration": 0.0,
        "tilt": 0.0,
        "attitude_error": 0.0,
        "penetration": 0.0,
        "contact_speed": 0.0,
    }
    previous_state = initial
    previous_contact = bool(np.any(ground.contact(initial)[1] > 0))
    digest = hashlib.sha256()
    last_vector = initial.as_vector()
    max_reference = {"speed": 0.0, "acceleration": 0.0, "jerk": 0.0}

    def observe(step, vector):
        return ControllerObservation(
            state=QuadState.from_vector(vector),
            timestamp=step.time_s,
            validity=True,
            source=ObservationSource.IDEAL_BENCHMARK,
        )

    def observe_context(step, committed, held_input):
        observation = (
            estimated_stream.observe(step, committed, held_input)
            if estimated
            else observe(step, committed.vector)
        )
        if estimated and estimated_stream.recovery is not None:
            recovery_event = estimated_stream.recovery.pop_event()
            if recovery_event is not None:
                mission.navigation_recovery_event(recovery_event)
        mission.sample_depth(step, committed)
        return observation

    def adapt_control_observation(step, observation):
        if estimated:
            adapted = estimated_gate.accept(observation, step)
            state = adapted.state
        else:
            adapted = ObservationAdapter.adapt(observation)
            if (
                not adapted.ready
                or adapted.controller_state is None
                or adapted.source != ObservationSource.IDEAL_BENCHMARK
            ):
                raise RuntimeError(
                    "Truth navigation requires an explicit valid benchmark observation"
                )
            if abs(adapted.timestamp - step.time_s) > 1e-12:
                raise RuntimeError("Navigation observation is stale; experiment terminated")
            state = adapted.controller_state
        return adapted, state

    def control(step, observation):
        nonlocal feedback, outer_command, contact_dwell, disarmed_at, completed_landing
        nonlocal startup_active
        nonlocal saturation_run, saturation_max, allocation_failures
        if full_mission:
            observation = mission.transform_observation(step, observation)
        try:
            adapted, state = adapt_control_observation(step, observation)
        except RuntimeError as error:
            if full_mission:
                mission.observation_failed(step, observation, error)
            raise
        if online:
            try:
                if full_mission:
                    mission.control(step, state, adapted.source.value)
                else:
                    mission.navigator.control(step, state, adapted.source.value)
            except RuntimeError as error:
                journal.event(
                    {
                        "kind": "observed_navigation_rejected",
                        "time_s": step.time_s,
                        "step_index": step.step_index,
                        "reason": str(error),
                        "localization_source": adapted.source.value,
                    }
                )
                raise
        segment, reference = plan.at(step.time_s)
        if full_mission:
            reference = mission.transform_reference(step, reference)
        if estimated:
            foot_height = state.position_world_m[2] + (ground.pads @ state.rotation_wb.T)[:, 2]
            penetration = np.maximum(0.0, protocol["ground"]["height_m"] - foot_height)
            contact_pads = int(np.sum(foot_height <= protocol["ground"]["height_m"]))
        else:
            penetration, normal, _ = ground.contact(state)
            contact_pads = int((normal > 1e-6).sum())
        if (
            segment.phase == "LAND"
            and contact_pads >= 2
            and np.linalg.norm(state.velocity_world_mps) <= protocol["gates"]["touchdown_speed_mps"]
        ):
            contact_dwell += inner_dt
        else:
            contact_dwell = 0.0
        if disarmed_at is None and contact_dwell >= protocol["gates"]["touchdown_dwell_s"]:
            disarmed_at = step.time_s
        armed = segment.phase != "READY" and disarmed_at is None
        if not armed:
            motors_stopped = (
                (
                    step.time_s - disarmed_at
                    >= max(
                        0.2,
                        estimated_protocol["touchdown_guard"]["motor_decay_time_constants"]
                        * protocol["motor_tau_s"],
                    )
                )
                if estimated and disarmed_at is not None
                else (np.max(plant.rotor_state.rotor_speed_radps) < 1 if not estimated else False)
            )
            if disarmed_at is not None and motors_stopped and contact_dwell >= 0.5:
                completed_landing = True
                if full_mission:
                    mission.landed(step)
            controls.write(
                json.dumps(
                    {
                        "time_s": step.time_s,
                        "phase": segment.phase,
                        "source": adapted.source.value,
                        "observation_timestamp_s": adapted.timestamp,
                        "armed": False,
                        "disarmed_at_s": disarmed_at,
                        "max_pad_penetration_m": float(penetration.max()),
                    }
                )
                + "\n"
            )
            return RotorCommand(np.zeros(params.frame.rotor_count))
        startup = mission.startup_command(step, params) if full_mission else None
        if startup is None:
            if step.step_index % outer_stride == 0 or outer_command is None or startup_active:
                outer_command = outer.update(state=state, reference=reference)
        else:
            outer_command = startup
        startup_active = startup is not None
        command = outer_command
        collective_startup = (
            startup is not None
            and mission.protocol["mission"]["takeoff_startup"]["model"]
            == "CERTIFIED_COLLECTIVE_SPOOLUP_V2"
        )
        if collective_startup:
            requested_wrench = Wrench(
                total_thrust_N=command.total_thrust_N, torque_body_Nm=np.zeros(3)
            )
            inner_cycle = None
            attitude_saturated = rate_saturated = False
        else:
            result = inner.step(
                state=state,
                reference=command.attitude_reference,
                total_thrust_N=command.total_thrust_N,
                dt_control_s=inner_dt,
                feedback=feedback,
            )
            requested_wrench = result.wrench
            inner_cycle = result.step_index
            attitude_saturated, rate_saturated = result.attitude_saturated, result.rate_saturated
        allocation = allocate(requested_wrench=requested_wrench, params=params)
        if not isinstance(allocation, AllocationResult):
            allocation_failures += 1
            journal.event(
                {
                    "kind": "allocation_failure",
                    "time_s": step.time_s,
                    "step_index": step.step_index,
                    "source": adapted.source.value,
                    "failure_reason": allocation.failure_reason.value,
                    "requested_wrench": allocation.requested_wrench.as_vector().tolist(),
                    "raw_allocation": allocation.raw_allocation_n0.tolist(),
                    "violation_index": allocation.violation_index,
                }
            )
            raise RuntimeError(
                "Allocation failure; navigation experiment terminated: "
                + allocation.failure_reason.value
            )
        feedback = AllocationFeedback.from_result(allocation, step_index=step.step_index)
        status = outer.status()
        outer_limited = any(
            flag.value in {"VERTICAL_ACCEL_LIMIT", "HORIZONTAL_ACCEL_LIMIT", "THRUST_LIMIT"}
            for flag in status.saturated
        )
        saturated = bool(
            attitude_saturated or rate_saturated or outer_limited or allocation.alpha != 1.0
        )
        saturation_run = saturation_run + inner_dt if saturated else 0.0
        saturation_max = max(saturation_max, saturation_run)
        if full_mission:
            mission.saturation(step, saturation_run, status, allocation)
        controls.write(
            json.dumps(
                {
                    "time_s": step.time_s,
                    "source": adapted.source.value,
                    **({"navigation_estimate_origin": estimated_stream.recovery.active}
                       if estimated and estimated_stream.recovery is not None else {}),
                    "observation_timestamp_s": adapted.timestamp,
                    "phase": segment.phase,
                    "outer_cycle": outer.step_count,
                    "inner_cycle": inner_cycle,
                    "inner_controller_active": not collective_startup,
                    "armed": True,
                    "thrust_N": requested_wrench.total_thrust_N,
                    "reference_wxyz": command.attitude_reference.q_ref_wb.tolist(),
                    "thrust_owner": "TAKEOFF_STARTUP" if startup is not None else "POSITION",
                    "allocation_alpha": allocation.alpha,
                    "saturated": saturated,
                    "rotor_command_radps2": allocation.rotor_speed_squared_radps2.tolist(),
                }
            )
            + "\n"
        )
        return RotorCommand(allocation.rotor_speed_squared_radps2)

    status, reason = "FAILED", "not completed"
    metrics = {}
    started = time.monotonic()
    make_state = QuadState.from_vector_compact if share_rk_stage else QuadState.from_vector
    try:
        runner = SimulationRunner(integrator=RungeKutta4Integrator())
        hooks = SchedulerHooks(
            on_sensor=None if estimated or online else observe,
            on_sensor_context=observe_context
            if online
            else estimated_stream.observe
            if estimated
            else None,
            on_control=control,
            on_plant_input=plant.advance_input,
            on_dynamics=mission.audit.dynamics(
                estimated_stream.dynamics if estimated else plant.state_derivative
            )
            if mission
            else estimated_stream.dynamics
            if estimated
            else plant.state_derivative,
        )
        for outcome in runner.iter_steps(
            spec=spec,
            initial_state=initial.as_vector(),
            hooks=hooks,
            initial_plant_input=plant.initial_input() if estimated or online else None,
        ):
            index = outcome.step.step_index + 1
            time_s = index * dt
            last_vector = vector = outcome.state
            state = make_state(vector)
            digest.update(vector.tobytes())
            segment, reference = plan.at(time_s)
            if share_rk_stage and ground.definitely_airborne(vector[2]):
                penetration_m, in_contact = 0., False
            else:
                penetration, normal, pad_velocity = ground.contact(state)
                penetration_m = float(penetration.max())
                in_contact = bool(np.any(normal > 1e-6))
            phase = "COMPLETED" if completed_landing else segment.phase
            if full_mission:
                phase = mission.mission_state
            sample = PoseSample(
                index,
                time_s,
                tuple(vector[:3]),
                tuple(vector[3:6]),
                tuple(vector[6:10]),
                tuple(vector[10:]),
                "ESTIMATED" if estimated else "IDEAL_BENCHMARK",
                scenario_id=scenario_id,
                mission_state=phase,
                reference_enu_m=tuple(reference.position_ref_world_m),
                world_json=mission.world_json if mission else "",
                world_sha256=mission.world_sha256 if mission else "",
            )
            journal.sample(sample)
            if mission:
                clearance, curve_bound = mission.audit.committed(
                    outcome.step.step_index, vector, dt
                )
                clearance_writer.writerow([index - 1, clearance, curve_bound])
            if on_sample is not None:
                on_sample(sample)
            if (
                index == 1
                or index % round(0.02 / dt) == 0
                or index == round(duration / dt)
                or (
                    online
                    and (mission.done if full_mission else mission.navigator.status == "COMPLETED")
                )
            ):
                writer.writerow(
                    [
                        index - 1,
                        time_s,
                        *vector,
                        sample.observation_source,
                        scenario_id,
                        phase,
                        *reference.position_ref_world_m,
                        *([mission.world_sha256] if mission else []),
                    ]
                )
            maximums["penetration"] = max(maximums["penetration"], penetration_m)
            if in_contact and not previous_contact:
                maximums["contact_speed"] = max(
                    maximums["contact_speed"],
                    float(np.max(np.abs(pad_velocity[normal > 1e-6, 2]))),
                    float(np.max(np.abs(ground.contact(previous_state)[2][:, 2]))),
                )
            if segment.phase != "READY" and disarmed_at is None:
                error = float(np.linalg.norm(vector[:3] - reference.position_ref_world_m))
                errors.append(error)
                speed = float(np.linalg.norm(vector[3:6]))
                maximums["speed"] = max(maximums["speed"], speed)
                rotation = rotation_from_quaternion(state.attitude_wb)
                maximums["tilt"] = max(
                    maximums["tilt"], math.degrees(math.acos(float(np.clip(rotation[2, 2], -1, 1))))
                )
                if outer_command is not None:
                    dot = abs(
                        float(np.dot(state.attitude_wb, outer_command.attitude_reference.q_ref_wb))
                    )
                    maximums["attitude_error"] = max(
                        maximums["attitude_error"], math.degrees(2 * math.acos(min(1.0, dot)))
                    )
                if not in_contact and not previous_contact:
                    maximums["acceleration"] = max(
                        maximums["acceleration"],
                        float(np.linalg.norm(vector[3:6] - previous_state.velocity_world_mps) / dt),
                    )
            for number, (arrival_s, target) in enumerate(plan.arrivals):
                if arrival_s - protocol["gates"]["arrival_dwell_s"] <= time_s <= arrival_s + 1e-10:
                    arrivals[number].append(
                        (
                            float(np.linalg.norm(vector[:3] - target)),
                            float(np.linalg.norm(vector[3:6])),
                        )
                    )
            max_reference["speed"] = max(
                max_reference["speed"], float(np.linalg.norm(reference.velocity_ref_world_mps))
            )
            max_reference["acceleration"] = max(
                max_reference["acceleration"],
                float(np.linalg.norm(reference.acceleration_ref_world_mps2)),
            )
            max_reference["jerk"] = max(
                max_reference["jerk"],
                segment.jerk(time_s),
            )
            previous_state, previous_contact = state, in_contact
            if online and (
                mission.done if full_mission else mission.navigator.status == "COMPLETED"
            ):
                break
        metrics = {
            "tracking_rms_m": float(np.sqrt(np.mean(np.square(errors)))) if errors else 0.0,
            "tracking_max_m": max(errors, default=0.0),
            "maximum_speed_mps": maximums["speed"],
            "maximum_airborne_acceleration_mps2": maximums["acceleration"],
            "maximum_tilt_deg": maximums["tilt"],
            "maximum_attitude_error_deg": maximums["attitude_error"],
            "maximum_pad_penetration_m": maximums["penetration"],
            "landing_contact_speed_mps": maximums["contact_speed"],
            "maximum_continuous_saturation_s": saturation_max,
            "allocation_failures": allocation_failures,
            "reference_speed_mps": max_reference["speed"],
            "reference_acceleration_mps2": max_reference["acceleration"],
            "reference_jerk_mps3": max_reference["jerk"],
            "arrival_error_m": max(
                (max(v[0] for v in rows) for rows in arrivals if rows), default=0.0
            ),
            "arrival_speed_mps": max(
                (max(v[1] for v in rows) for rows in arrivals if rows), default=0.0
            ),
            "hover_tail_rms_m": max(
                (
                    float(np.sqrt(np.mean(np.square([v[0] for v in rows]))))
                    for rows in arrivals
                    if rows
                ),
                default=0.0,
            ),
        }
        if mission:
            mission.audit.finish()
        if online:
            mission.finish()
        gates = protocol["gates"]
        if estimated:
            metrics.update(
                estimated_stream.metrics(),
                invalid_consumer_acceptances=estimated_gate.accepted_invalid,
                truth_fallback_count=sum(
                    count
                    for source, count in estimated_gate.accepted_sources.items()
                    if source != "ESTIMATED"
                ),
                landing_final_rotor_speed_radps=float(np.max(plant.rotor_state.rotor_speed_radps))
                if scenario["land"]
                else 0.0,
                landing_missing_contact_pads=max(
                    0, 2 - int(np.sum(ground.contact(QuadState.from_vector(last_vector))[1] > 1e-6))
                )
                if scenario["land"]
                else 0,
            )
            gates = {**gates, **estimated_protocol["gates"]}
        violations = [
            f"{name}: {value} > {gates[name]}"
            for name, value in metrics.items()
            if value > gates[name] + 1e-10
        ]
        if duration_override is None:
            if not all(arrivals):
                violations.append("An arrival dwell was not observed")
            if scenario["land"] and not completed_landing:
                violations.append("Landing contact and motor stop were not completed")
        status = "COMPLETED" if not violations else "FAILED"
        reason = "; ".join(violations)
    except BaseException as error:
        metrics["exception"] = repr(error)
        status = "INTERRUPTED" if isinstance(error, KeyboardInterrupt) else "FAILED"
        reason = repr(error)
        raise
    finally:
        if ground_execution is not None:
            journal.manifest["ground_attitude_report"] = ground.report()
        trajectory.close()
        controls.close()
        if clearance_stream is not None:
            clearance_stream.close()
            journal.manifest["continuous_audit"] = mission.audit.report()
        if online:
            mission.close()
            journal.manifest["observed_navigation"] = mission.report()
        if estimated_stream is not None:
            estimated_stream.close()
            journal.manifest.update(
                estimation_metrics=estimated_stream.metrics(),
                covariance_minimum_eigenvalue=estimated_stream.minimum_covariance,
                estimator_sample_count=estimated_stream.count,
                estimator_aiding_count=estimated_stream.aiding_count,
                accepted_controller_sources=dict(estimated_gate.accepted_sources),
                accepted_controller_count=estimated_gate.accepted_count,
            )
        journal.manifest.update(
            metrics=metrics,
            state_sha256=digest.hexdigest(),
            final_state=last_vector.tolist(),
            completed_landing=completed_landing,
            disarmed_at_s=disarmed_at,
            elapsed_wall_s=time.monotonic() - started,
        )
        if mission and scenario["land"]:
            journal.manifest["mission_physical_final"] = {
                "time_s": journal.count * dt,
                "maximum_rotor_speed_radps": float(np.max(plant.rotor_state.rotor_speed_radps)),
                "contact_pad_count": int(
                    np.sum(ground.contact(QuadState.from_vector(last_vector))[1] > 1e-6)
                ),
                "speed_mps": float(np.linalg.norm(last_vector[3:6])),
            }
        journal.finish(status, reason)
    result = {
        "run_id": run_id,
        "scenario_id": scenario_id,
        "status": status,
        "reason": reason,
        "manifest": str(journal.path / "manifest.json"),
        "trajectory": str(trajectory_path),
        "metrics": metrics,
        "state_sha256": digest.hexdigest(),
    }
    print(json.dumps(result), flush=True)
    return result
