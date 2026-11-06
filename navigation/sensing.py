"""Truth-to-simulated-sensor boundary and audit, isolated from the estimator/control."""

from __future__ import annotations

import json
import math
from contextlib import suppress
from dataclasses import replace
from time import perf_counter

import numpy as np

from core.contracts import ObservationSource, ObservationValidity
from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.state import QuadState, euler_zyx_from_quaternion
from estimation.navigation.delayed import navigation_estimator
from navigation.ground import CompliantGround
from navigation.unit_attitude_ground import UnitAttitudeGround
from navigation.heading_shadow_log import write_record as write_shadow_record
from simulation.runner import SensorContext
from simulation.sensors import IdealImu


class EstimatedNavigationStream:
    def __init__(self, *, plant, environment, protocol, params, journal, fault=None,
                 share_rk_stage=False):
        if type(environment) not in (CompliantGround, UnitAttitudeGround) \
                or not environment.pure_acceleration_evaluation:
            raise TypeError("Navigation sensing requires an audited pure environment")
        if fault is not None and fault not in protocol["faults"]["cases"]:
            raise ValueError("Unknown frozen navigation fault")
        self.plant = plant
        self.share_rk_stage = share_rk_stage
        self.protocol = protocol
        self.journal = journal
        self.fault = fault
        self.imu = IdealImu(
            gravity_mps2=params.environment.gravity_mps2, random_seed=protocol.get("seed", 20261019)
        )
        self.filter = navigation_estimator(
            protocol["estimator"], gravity_mps2=params.environment.gravity_mps2
        )
        self.heading_bias_application_report = None
        if "heading_bias_application" in protocol:
            if (
                "position_recovery" in protocol
                or "delayed_position_fusion" in protocol["estimator"]
            ):
                raise ValueError("Calibrated heading does not support delayed fusion/recovery")
            from navigation.heading_bias_application import create_estimator

            self.filter, self.heading_bias_application_report = create_estimator(
                protocol["estimator"], protocol["heading_bias_application"],
                gravity_mps2=params.environment.gravity_mps2,
            )
            self.journal.manifest["heading_bias_application"] = self.heading_bias_application_report
        self.recovery = self.backup_sensor = self.backup_trace = None
        if "position_recovery" in protocol:
            from estimation.navigation.recovery import PositionFailover
            from navigation.recovery_sensor import SimulatedBackupPosition

            settings = protocol["position_recovery"]
            self.recovery = PositionFailover(
                self.filter, protocol["estimator"], settings,
                gravity_mps2=params.environment.gravity_mps2,
            )
            self.backup_sensor = SimulatedBackupPosition(settings)
            self.backup_trace = (journal.path / "backup-position.jsonl").open("x", encoding="utf-8")
        self.trace = (journal.path / "estimation.jsonl").open("x", encoding="utf-8")
        self.count = 0
        self.maximum = np.zeros(4)
        self.squares = np.zeros(3)
        self.quaternion_norm_error = 0.0
        self.minimum_covariance = math.inf
        self.aiding_count = 0
        self.rejection_time = None
        self.integrated_dt = 0.0
        self.delta_velocity = np.zeros(3)
        self.delta_angle = np.zeros(3)
        self.quadrature = []
        self.quadrature_index = None
        self.last_integrated_index = -1
        self.gravity_world = np.array([0.0, 0.0, -params.environment.gravity_mps2])
        self.noise = self.noise_trace = None
        self.heading_perturbation = self.heading_trace = None
        self.heading_source = self.heading_source_trace = None
        if "heading_source" in protocol:
            from navigation.heading_source import SimulatedHeadingSource

            self.heading_source = SimulatedHeadingSource(protocol["heading_source"])
            self.heading_source_trace = (journal.path / "heading-source.jsonl").open(
                "x", encoding="utf-8"
            )
        if "heading_perturbation" in protocol:
            from navigation.heading_perturbation import HeadingPerturbation

            self.heading_perturbation = HeadingPerturbation(protocol["heading_perturbation"])
            self.heading_trace = (journal.path / "heading-perturbation.jsonl").open(
                "x", encoding="utf-8"
            )
        self.transport = self.transport_trace = None
        if "position_transport" in protocol:
            from navigation.position_transport import PositionTransport

            self.transport = PositionTransport(protocol["position_transport"], protocol["imu_dt_s"])
            self.transport_trace = (journal.path / "position-transport.jsonl").open(
                "x", encoding="utf-8"
            )
        if "measurement_noise" in protocol:
            from navigation.measurement_noise import WhiteMeasurementNoise

            self.noise = WhiteMeasurementNoise(protocol["measurement_noise"], protocol["imu_dt_s"])
            self.noise_trace = (journal.path / "measurement-noise.jsonl").open(
                "x", encoding="utf-8"
            )
        self.shadow_sensor = self.heading_shadow = None
        self.reference_trace = self.shadow_trace = None
        self.shadow_log = None
        self.shadow_callback_max_wall_s = 0.0
        self.shadow_uses_delivered_position = False
        self.shadow_rebuild_requests = []
        self.shadow_rebuild_request_index = 0
        if "heading_shadow" in protocol:
            from navigation.heading_shadow import (
                GUARDED_POSITION_MODEL,
                REBUILD_POSITION_MODEL,
                validate_shadow,
            )

            self.shadow_sensor, self.heading_shadow = validate_shadow(
                protocol["heading_shadow"], activate=True
            )
            self.shadow_uses_delivered_position = (
                protocol["heading_shadow"]["monitor"]["model"]
                in (GUARDED_POSITION_MODEL, REBUILD_POSITION_MODEL)
            )
            self.shadow_rebuild_requests = [
                dict(r) for r in protocol["heading_shadow"].get("rebuild_requests", [])
            ]
            if "logging" in protocol["heading_shadow"]:
                from navigation.heading_shadow_log import ProcessShadowLog

                try:
                    self.shadow_log = ProcessShadowLog(
                        journal.path, protocol["heading_shadow"]["logging"]
                    )
                except Exception:
                    if hasattr(self.heading_shadow,"close"):
                        self.heading_shadow.close()
                    raise
                self.reference_trace, self.shadow_trace = (
                    self.shadow_log.reference, self.shadow_log.shadow
                )
            else:
                self.reference_trace = (journal.path / "heading-reference.jsonl").open(
                    "x", encoding="utf-8"
                )
                self.shadow_trace = (journal.path / "heading-shadow.jsonl").open(
                    "x", encoding="utf-8"
                )

    def _observe_heading_shadow(self, packet, context):
        """Best-effort observer errors cannot invalidate the primary estimator."""
        if self.heading_shadow is None:
            return
        started = perf_counter()
        try:
            if getattr(self,"shadow_log",None) is not None:
                self.shadow_log.check()
            fix, record = self.shadow_sensor.sample(
                context.time_s, euler_zyx_from_quaternion(context.state.attitude_wb)[2]
            )
            if record is not None:
                write_shadow_record(self.reference_trace,record)
            requests = getattr(self, "shadow_rebuild_requests", [])
            index = getattr(self, "shadow_rebuild_request_index", 0)
            if index < len(requests) and context.time_s >= requests[index]["time_s"] - 1e-9:
                self.shadow_rebuild_request_index = index + 1
                request_event = self.heading_shadow.request_rebuild(
                    requests[index], packet, fix,
                    primary_status=getattr(self.filter.status, "value", self.filter.status),
                )
                write_shadow_record(self.shadow_trace, request_event)
            event = self.heading_shadow.observe(packet, fix)
            if event is not None:
                for item in event if isinstance(event, list) else [event]:
                    write_shadow_record(self.shadow_trace,item)
        except Exception as error:
            event = self.heading_shadow.fail(
                context.time_s, "UNAVAILABLE_PROCESSING_ERROR", repr(error)
            )
            if event is not None:
                with suppress(Exception):
                    write_shadow_record(self.shadow_trace,event)
        finally:
            self.shadow_callback_max_wall_s = max(
                getattr(self, "shadow_callback_max_wall_s", 0.0), perf_counter()-started
            )

    def dynamics(self, step, stage_state, plant_input):
        """Observe existing RK4 force quadrature without changing its derivative/state.

        This integrates IMU measurements, not a second vehicle state. No RK stage is
        emitted as a state observation; packets are released at committed boundaries.
        """
        if plant_input.source_step_index != step.step_index:
            raise ValueError("IMU quadrature requires the current held plant input")
        if self.quadrature and self.quadrature_index != step.step_index:
            raise ValueError("Incomplete IMU quadrature at a physics boundary")
        self.quadrature_index = step.step_index
        if self.share_rk_stage:
            derivative, state = self.plant.derivative_and_stage(step, stage_state, plant_input)
        else:
            derivative = self.plant.state_derivative(step, stage_state, plant_input)
            state = QuadState.from_vector(stage_state)
        self.quadrature.append(
            (
                state.rotation_wb.T @ (derivative[3:6] - self.gravity_world),
                state.angular_velocity_body_radps.copy(),
            )
        )
        if len(self.quadrature) == 4:
            weights = np.array([1.0, 2.0, 2.0, 1.0]) / 6
            self.delta_velocity += (
                step.dt_physics_s * weights @ np.array([row[0] for row in self.quadrature])
            )
            self.delta_angle += (
                step.dt_physics_s * weights @ np.array([row[1] for row in self.quadrature])
            )
            self.integrated_dt += step.dt_physics_s
            self.last_integrated_index = step.step_index
            self.quadrature.clear()
        return derivative

    def observe(self, step, committed, held_input):
        packet = None
        try:
            if (
                committed.step_index != step.step_index
                or held_input.source_step_index != step.step_index - 1
            ):
                raise ValueError(
                    "Navigation sensor provenance does not match committed/preceding input"
                )
            derivative = self.plant.state_derivative(step, committed.vector, held_input)
            context = SensorContext(
                time_s=step.time_s,
                physics_step_index=step.step_index,
                dt_physics_s=step.dt_physics_s,
                committed_state=committed,
                previous_held_plant_input=held_input,
                acceleration_world_mps2=derivative[3:6],
                source=ObservationSource.ESTIMATED,
            )
            measurement = self.imu.sample(
                state=context.state,
                time_s=context.time_s,
                acceleration_world_mps2=context.acceleration_world_mps2,
            )
            aiding_stride = round(self.protocol["aiding_dt_s"] / step.dt_physics_s)
            position = heading = None
            injected = (
                self.fault is not None
                and step.time_s >= self.protocol["faults"]["injection_time_s"] - 1e-12
            )
            if step.step_index % aiding_stride == 0:
                if not (injected and self.fault == "position_dropout"):
                    fix_position = context.state.position_world_m.copy()
                    if injected and self.fault == "position_outlier":
                        fix_position[0] += 1.0
                    position = PositionFix(context.time_s, fix_position)
                heading = HeadingFix(
                    context.time_s, euler_zyx_from_quaternion(context.state.attitude_wb)[2]
                )
                if self.heading_source is not None:
                    heading, source_record = self.heading_source.apply(heading)
                    self.heading_source_trace.write(json.dumps(source_record) + "\n")
                    self.heading_source_trace.flush()
                self.aiding_count += 1
            if injected and self.fault == "stale_imu":
                measurement = ImuMeasurement(
                    time_s=measurement.time_s - 0.01,
                    angular_velocity_body_radps=measurement.angular_velocity_body_radps,
                    specific_force_body_mps2=measurement.specific_force_body_mps2,
                )
                position = heading = None
            if self.count and self.last_integrated_index != step.step_index - 1:
                raise ValueError("IMU integration does not end at the committed boundary")
            packet = NavigationMeasurements(
                measurement,
                position,
                heading,
                integrated_dt_s=self.integrated_dt,
                delta_velocity_body_mps=self.delta_velocity if self.integrated_dt else None,
                delta_angle_body_rad=self.delta_angle if self.integrated_dt else None,
            )
            self.integrated_dt = 0.0
            self.delta_velocity = np.zeros(3)
            self.delta_angle = np.zeros(3)
            if self.noise is not None:
                packet, noise_record = self.noise.apply(packet)
                measurement, position, heading = packet.imu, packet.position, packet.heading
                noise_record["packet"] = {
                    "gyro": measurement.angular_velocity_body_radps.tolist(),
                    "force": measurement.specific_force_body_mps2.tolist(),
                    "position": position.position_enu_m.tolist() if position else None,
                    "heading": heading.yaw_rad if heading else None,
                    "delta_velocity": packet.delta_velocity_body_mps.tolist()
                    if packet.delta_velocity_body_mps is not None
                    else None,
                    "delta_angle": packet.delta_angle_body_rad.tolist()
                    if packet.delta_angle_body_rad is not None
                    else None,
                }
                self.noise_trace.write(json.dumps(noise_record) + "\n")
                self.noise_trace.flush()  # Includes the packet even if the filter rejects it.
            if self.heading_perturbation is not None:
                packet, heading_record = self.heading_perturbation.apply(packet)
                measurement, position, heading = packet.imu, packet.position, packet.heading
                if heading_record is not None:
                    self.heading_trace.write(json.dumps(heading_record) + "\n")
                    self.heading_trace.flush()  # Also retain the rejected heading packet.
            if not self.shadow_uses_delivered_position:
                self._observe_heading_shadow(packet, context)
            backup_fix = None
            if self.backup_sensor is not None and step.step_index % aiding_stride == 0:
                backup_fix, backup_record = self.backup_sensor.sample(
                    context.time_s, context.state.position_world_m
                )
                self.backup_trace.write(json.dumps(backup_record) + "\n")
                self.backup_trace.flush()
            if self.transport is not None:
                packet, transport_record = self.transport.apply(packet)
                self.transport_trace.write(json.dumps(transport_record) + "\n")
                self.transport_trace.flush()
                measurement, position, heading = packet.imu, packet.position, packet.heading
            if self.shadow_uses_delivered_position:
                self._observe_heading_shadow(packet, context)
            if self.recovery is not None:
                observation = self.recovery.process(packet, backup_fix, initial=self.count == 0)
                if self.recovery.pending_event is not None:
                    self.journal.event(self.recovery.pending_event)
            elif self.count == 0:
                observation = self.filter.initialize(packet, stationary_prior=True)
            else:
                observation = self.filter.update(packet)
            observation = replace(observation, sample_index=step.step_index)
            if injected and self.fault == "wrong_source":
                observation = replace(observation, source=ObservationSource.IDEAL_BENCHMARK)
            if injected and self.fault == "invalid_fields":
                observation = replace(
                    observation, validity=False, field_validity=ObservationValidity.all_invalid()
                )
            # This audit owns truth; neither its errors nor the true state enter control.
            estimate = observation.state
            errors = np.array(
                [
                    np.linalg.norm(estimate.position_world_m - context.state.position_world_m),
                    np.linalg.norm(estimate.velocity_world_mps - context.state.velocity_world_mps),
                    math.degrees(
                        2
                        * math.acos(
                            min(
                                1.0,
                                abs(float(np.dot(estimate.attitude_wb, context.state.attitude_wb))),
                            )
                        )
                    ),
                    np.linalg.norm(
                        estimate.angular_velocity_body_radps
                        - context.state.angular_velocity_body_radps
                    ),
                ]
            )
            self.maximum = np.maximum(self.maximum, errors)
            self.squares += errors[:3] ** 2
            self.count += 1
            self.quaternion_norm_error = max(
                self.quaternion_norm_error, abs(np.linalg.norm(estimate.attitude_wb) - 1)
            )
            active_filter = self.recovery.active_filter if self.recovery else self.filter
            self.minimum_covariance = min(self.minimum_covariance, active_filter.minimum_eigenvalue)
            self.trace.write(
                json.dumps(
                    {
                        "time_s": context.time_s,
                        "sample_index": step.step_index,
                        "held_input_index": held_input.source_step_index,
                        "integrated_interval_s": packet.integrated_dt_s,
                        "integrated_last_physics_index": self.last_integrated_index,
                        "delta_velocity_body_mps": packet.delta_velocity_body_mps.tolist()
                        if packet.delta_velocity_body_mps is not None
                        else None,
                        "delta_angle_body_rad": packet.delta_angle_body_rad.tolist()
                        if packet.delta_angle_body_rad is not None
                        else None,
                        "source": observation.source.value,
                        **({"navigation_estimate_origin": self.recovery.active}
                           if self.recovery is not None else {}),
                        "imu_gyro": measurement.angular_velocity_body_radps.tolist(),
                        "imu_specific_force": measurement.specific_force_body_mps2.tolist(),
                        "position_fix": position.position_enu_m.tolist() if position else None,
                        **({"position_fix_time_s": position.time_s if position else None}
                           if self.transport is not None else {}),
                        **(
                            {"delayed_position_fusion": self.filter.fusion_record}
                            if "delayed_position_fusion" in self.protocol["estimator"]
                            and (self.recovery is None or self.recovery.active == "PRIMARY")
                            else {}
                        ),
                        "heading_fix": heading.yaw_rad if heading else None,
                        **({"heading_sensor_epoch": heading.sensor_epoch if heading else None}
                           if self.heading_source is not None else {}),
                        "estimate_state": estimate.as_vector().tolist(),
                        **({
                            "shared_heading_bias_mean_rad": self.filter.bias_mean_rad,
                            "shared_heading_bias_variance_rad2": self.filter.bias_variance_rad2,
                            "state_heading_bias_cross_covariance": (
                                self.filter.covariance[:9, 9].tolist()
                            ),
                            "heading_consider_covariance": self.filter.covariance.tolist(),
                        } if self.heading_bias_application_report is not None
                           and self.heading_bias_application_report["active"] else {}),
                        "truth_state_audit_only": context.state.as_vector().tolist(),
                        "errors_p_v_att_omega": errors.tolist(),
                        "minimum_covariance_eigenvalue": active_filter.minimum_eigenvalue,
                        **(
                            {
                                "innovation_records": active_filter.innovation_records,
                                "covariance_diagonal": np.diag(active_filter.covariance).tolist(),
                            }
                            if self.protocol.get("noise_matching")
                            else {}
                        ),
                    }
                )
                + "\n"
            )
            return observation
        except Exception as error:
            self.rejection_time = step.time_s
            self.journal.event(
                {
                    "kind": "sensor_rejected",
                    "stage": "estimated_sensor",
                    "time_s": step.time_s,
                    "step_index": step.step_index,
                    "fault": self.fault,
                    "held_input_index": held_input.source_step_index,
                    "reason": repr(error),
                    **(
                        {"innovation_records": self.filter.innovation_records}
                        if self.protocol.get("noise_matching")
                        else {}
                    ),
                    "imu_time_s": packet.imu.time_s if packet else None,
                    "position_fix": packet.position.position_enu_m.tolist()
                    if packet and packet.position
                    else None,
                    "heading_fix": packet.heading.yaw_rad if packet and packet.heading else None,
                    **({"heading_sensor_epoch": packet.heading.sensor_epoch
                        if packet and packet.heading else None}
                       if self.heading_source is not None else {}),
                }
            )
            raise

    def metrics(self):
        rms = np.sqrt(self.squares / max(1, self.count))
        return {
            "estimate_position_max_m": float(self.maximum[0]),
            "estimate_velocity_max_mps": float(self.maximum[1]),
            "estimate_attitude_max_deg": float(self.maximum[2]),
            "estimate_angular_velocity_max_radps": float(self.maximum[3]),
            "estimate_position_rms_m": float(rms[0]),
            "estimate_velocity_rms_mps": float(rms[1]),
            "estimate_attitude_rms_deg": float(rms[2]),
            "quaternion_norm_error": float(self.quaternion_norm_error),
        }

    def close(self):
        self.trace.close()
        if self.heading_shadow is not None:
            if hasattr(self.heading_shadow, "close"):
                try:
                    event = self.heading_shadow.close()
                    if event is not None:
                        write_shadow_record(self.shadow_trace,event)
                except Exception as error:
                    self.heading_shadow.fail(self.heading_shadow.last_time or 0.0,
                                             "UNAVAILABLE_PROCESSING_ERROR", repr(error))
            for stream in (self.reference_trace, self.shadow_trace):
                try:
                    stream.close()
                except Exception as error:
                    self.heading_shadow.fail(self.heading_shadow.last_time or 0.0,
                                             "UNAVAILABLE_PROCESSING_ERROR", repr(error))
            if getattr(self,"shadow_log",None) is not None:
                logging_report = self.shadow_log.close()
                self.journal.manifest["heading_shadow_logging_report"] = logging_report
                if not logging_report["drained"]:
                    self.heading_shadow.fail(self.heading_shadow.last_time or 0.0,
                                             "UNAVAILABLE_PROCESSING_ERROR",
                                             "Shadow log did not drain")
            self.journal.manifest["heading_shadow_report"] = self.heading_shadow.report()
            self.journal.manifest["heading_shadow_report"]["position_input_stage"] = (
                "MAIN_DELIVERED_POSITION_AFTER_TRANSPORT"
                if getattr(self, "shadow_uses_delivered_position", False)
                else "RAW_POSITION_BEFORE_TRANSPORT"
            )
            self.journal.manifest["heading_shadow_report"]["maximum_stream_callback_wall_s"] = (
                self.shadow_callback_max_wall_s
            )
        if self.heading_source_trace is not None:
            self.heading_source_trace.close()
        if self.heading_bias_application_report is not None:
            self.journal.manifest["heading_bias_application_terminal"] = {
                "estimator_status": self.filter.status.value,
                "rejected_at_s": self.rejection_time,
                "heading_time_s": self.filter.heading_time,
            }
        if self.heading_trace is not None:
            self.heading_trace.close()
        if self.backup_trace is not None:
            self.backup_trace.close()
            self.journal.manifest["position_recovery_report"] = {
                "active": self.recovery.active,
                "primary_status": self.filter.status.value,
                "backup_status": self.recovery.backup.status.value,
                "backup_error": self.recovery.backup_error,
                "switch_event": self.recovery.switch_event,
            }
        if self.noise_trace is not None:
            self.noise_trace.close()
        if self.transport_trace is not None:
            self.transport_trace.close()
            self.journal.manifest["position_transport_report"] = {
                "estimator_status": self.filter.status.value,
                "rejected_at_s": self.rejection_time,
                "pending_fixes": len(self.transport.pending),
            }
        if "delayed_position_fusion" in self.protocol["estimator"]:
            self.journal.manifest["delayed_position_fusion_report"] = {
                "delayed_updates": self.filter.delayed_updates,
                "replayed_intervals": self.filter.replayed_intervals,
                "retained_imu_boundaries": len(self.filter._history),
                "maximum_delay_s": self.filter.maximum_delay_s,
            }
