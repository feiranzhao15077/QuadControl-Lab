"""Compose the existing guarded forest flight; rendering never supplies feedback."""

from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration, make_mission
from navigation.operator_task import (
    AUTHORITY,
    DISPLAY_SCHEMA,
    MissionTask,
    OperatorMission,
    validate_task,
)

LIVE_CASES = ("forest_l2_medium", "forest_l1_medium")


class LiveAutonomyFlight:
    def __init__(self, case_id: str, *, screened_clearance: bool = False,
                 mission_task: MissionTask | None = None, source_request_id: str = "",
                 rolling_straight: bool = False, rolling_curve: bool = False,
                 curve_speed_100: bool = False, prepared_state_imu: bool = False,
                 reuse_depth_crosses: bool = False, prepared_inertia: bool = False,
                 async_rolling: bool = False):
        if case_id not in LIVE_CASES:
            raise ValueError("Unsupported live mission")
        if curve_speed_100 and (case_id != "forest_l1_medium" or rolling_straight or rolling_curve):
            raise ValueError("The 1.0 m/s preset requires L1 and a single live mode")
        self.curve_speed_100 = curve_speed_100
        if async_rolling and not curve_speed_100:
            raise ValueError("Async rolling requires the 1.0 m/s preset")
        self.async_rolling = async_rolling
        self.async_spec = None
        if async_rolling:
            root = Path(__file__).resolve().parents[1]
            async_path = root / "configs/autonomy/async_curve_v5.json"
            self.async_spec = json.loads(async_path.read_bytes())
            for name, digest in self.async_spec["dependencies"].items():
                if hashlib.sha256((root / name).read_bytes()).hexdigest() != digest:
                    raise ValueError("Frozen async dependency changed: " + name)
        prepared_inertia = prepared_inertia or async_rolling
        if prepared_inertia and not curve_speed_100:
            raise ValueError("Prepared inertia requires the 1.0 m/s preset")
        self.prepared_inertia = prepared_inertia
        reuse_depth_crosses = reuse_depth_crosses or prepared_inertia
        if reuse_depth_crosses and not curve_speed_100:
            raise ValueError("Depth cross reuse requires the 1.0 m/s preset")
        self.reuse_depth_crosses = reuse_depth_crosses
        prepared_state_imu = prepared_state_imu or reuse_depth_crosses
        if prepared_state_imu and not curve_speed_100:
            raise ValueError("Prepared state/IMU execution requires the 1.0 m/s preset")
        self.prepared_state_imu = prepared_state_imu
        rolling_curve = rolling_curve or curve_speed_100
        self.speed_spec = None
        if curve_speed_100:
            spec_path = Path(__file__).resolve().parents[1] / "configs/autonomy/curve_speed_100_sparse_original_start_v1.json"
            self.speed_spec = json.loads(spec_path.read_bytes())
            for name, digest in self.speed_spec["dependencies"].items():
                if hashlib.sha256((spec_path.parents[2] / name).read_bytes()).hexdigest() != digest:
                    raise ValueError("Frozen speed dependency changed: " + name)
        self.case_id = case_id
        self.rolling_straight = rolling_straight
        self.rolling_curve = rolling_curve
        if rolling_straight and rolling_curve:
            raise ValueError("Choose a single rolling mode")
        if (rolling_straight or rolling_curve) and mission_task is not None:
            raise ValueError("Rolling mode currently supports the preset route only")
        self.screened_clearance = screened_clearance or rolling_straight or rolling_curve
        _, _, self.protocol, self.case = configuration(case_id)
        self.operator_task = mission_task
        self.source_request_id = source_request_id
        self.mission = None
        self._display_segment = None
        self._display_reference = None
        self.task = mission_task or MissionTask((tuple(self.case["goal_m"]),))
        if mission_task is not None:
            self.task = self.validate_task(mission_task.payload())
        self.configuration_sha256 = hashlib.sha256(
            json.dumps(
                {"case_id": case_id, "protocol": self.protocol, "case": self.case,
                 **({"async_planning_execution": "OBSERVED_FUTURE_JOIN_PROCESS_V1",
                     "async_protocol": self.async_spec} if async_rolling else {}),
                 **({"angular_solve_execution": "ADMITTED_DIAGONAL_INERTIA_V1",
                     "angular_solve_source_sha256": hashlib.sha256(b"".join(
                         (Path(__file__).resolve().parents[1] / name).read_bytes()
                         for name in ("core/dynamics/admitted_inertia.py",
                                      "simulation/dynamics/admitted_inertia.py",
                                      "navigation/inertia_viewer_runtime.py",
                                      "simulation/runner/assembly.py"))).hexdigest()}
                    if prepared_inertia else {}),
                 **({"beam_clip_execution": "REUSED_DIRECTED_PLANE_CROSSES_V1",
                     "beam_clip_source_sha256": hashlib.sha256(b"".join(
                         (Path(__file__).resolve().parents[1] / name).read_bytes()
                         for name in ("navigation/reused_beam.py", "navigation/reused_depth.py",
                                      "navigation/reused_viewer_runtime.py"))).hexdigest()}
                    if reuse_depth_crosses else {}),
                 **({"state_imu_execution": "PREPARED_STATE_AND_IMU_V1",
                     "state_imu_source_sha256": hashlib.sha256(b"".join(
                         (Path(__file__).resolve().parents[1] / name).read_bytes()
                         for name in ("simulation/runner/prepared_state.py", "navigation/prepared_imu.py",
                                      "navigation/prepared_viewer_runtime.py", "simulation/runner/assembly.py",
                                      "navigation/benchmark.py"))).hexdigest()}
                    if prepared_state_imu else {}),
                 **({"clearance_execution": "SCREENED_EXACT_CLEARANCE_V1"}
                    if self.screened_clearance else {}),
                 **({"operator_task": self.task.payload()} if mission_task is not None else {}),
                 **({"rolling_model": "OBSERVED_COLLINEAR_C2_ROLLING_V1"}
                    if rolling_straight else {}),
                 **({"rolling_model": "OBSERVED_CURVED_ROLLING_EXPERIMENT_V1"}
                    if rolling_curve else {}),
                 **({"speed_preset": self.speed_spec,
                     "speed_execution": "ENDPOINT_AND_BATCHED_VIEW_SCREEN_V1",
                     "speed_map_sha256": hashlib.sha256(
                         (Path(__file__).resolve().parents[1] / "navigation/batched_view_map.py").read_bytes()
                     ).hexdigest(),
                     "rigid_body_execution": "PREPARED_SCALAR_CROSS_V1",
                     "rigid_body_source_sha256": hashlib.sha256(
                         (Path(__file__).resolve().parents[1] / "core/dynamics/prepared_rigid_body.py").read_bytes()
                         + (Path(__file__).resolve().parents[1] / "simulation/dynamics/prepared.py").read_bytes()
                     ).hexdigest(),
                     "speed_volume_sha256": hashlib.sha256(
                         (Path(__file__).resolve().parents[1] / "navigation/prepared_free_volume.py").read_bytes()
                     ).hexdigest(),
                     "speed_runtime_sha256": hashlib.sha256(
                         (Path(__file__).resolve().parents[1] / "navigation/curve_viewer_runtime.py").read_bytes()
                     ).hexdigest()} if curve_speed_100 else {})},
                sort_keys=True,
                separators=(",", ":"),
                allow_nan=False,
            ).encode()
        ).hexdigest()

    def validate_task(self, payload):
        return validate_task(
            payload, start=self.case["start_m"],
            height=self.protocol["navigation"]["cruise_height_m"],
            grid=self.protocol["planner"]["grid_m"],
            path_limit=self.protocol["navigation"]["maximum_executed_path_m"],
        )

    def task_display(self, editable):
        coordinator = self.mission.coordinator if self.mission is not None else None
        reached = len(coordinator.reached) if coordinator is not None \
            and hasattr(coordinator, "reached") else int(
                coordinator is not None and coordinator.nav.status == "COMPLETED"
            )
        return {
            "schema": DISPLAY_SCHEMA, "authority": AUTHORITY,
            "sha256": self.task.sha256, "source_request_id": self.source_request_id,
            "source": "OPERATOR_PRESTART" if self.operator_task is not None else "DEFAULT_PRESET",
            "editable": editable, "waypoints": self.task.payload()["waypoints"],
            "target_index": getattr(coordinator, "target_index", 0),
            "completed_count": reached,
            "admission": "SANITY_ONLY_ROUTE_AND_TAKEOFF_STILL_REQUIRE_OBSERVED_CERTIFICATION",
        }

    def rolling_display(self, sim_time_s):
        from navigation.rolling import MODEL, RollingSegment

        if self.rolling_curve:
            return self.curve_display(sim_time_s)
        nav = self.mission.navigator if self.mission is not None else None
        segment = nav.plan.at(sim_time_s)[0] if nav is not None else None
        return {
            "schema": "quadcontrol.rolling-display.v1", "model": MODEL,
            "authority": "REFERENCE_PLANNING_ONLY", "preset_only": True,
            "attempts": nav.rolling_attempts if nav is not None else 0,
            "commits": nav.rolling_commits if nav is not None else 0,
            "reference_speed_mps": .15,
            "status": "INITIALIZING" if segment is None else "ROLLING_SEGMENT"
            if isinstance(segment, RollingSegment) else "STOP_TO_STOP_SEGMENT"
            if segment.phase == "NAVIGATE" else "HOLD_OR_VERTICAL",
        }

    def curve_display(self, sim_time_s):
        from navigation.curve_certificate import CurveSegment
        from navigation.curve_navigation import MODEL
        from navigation.rolling import RollingSegment

        nav = self.mission.navigator if self.mission is not None else None
        coordinator = self.mission.coordinator if self.mission is not None else None
        segment = coordinator.reference.at(sim_time_s)[0] if coordinator is not None else None
        status = "INITIALIZING" if segment is None else "HOLD_OR_VERTICAL"
        reference = None
        if segment is not None and segment.phase == "NAVIGATE":
            curve = isinstance(segment, CurveSegment)
            status = ("CURVE_SEGMENT" if curve else "ROLLING_SEGMENT"
                      if isinstance(segment, RollingSegment) else "STOP_TO_STOP_SEGMENT")
            if segment is not self._display_segment:
                self._display_segment = segment
                self._display_reference = {
                    "start_s": segment.start_s, "duration_s": segment.duration_s,
                    "certificate_sha256": nav.active_curve_proof["certificate_sha256"] if curve else "",
                    "points_enu_m": [
                        float(component)
                        for i in range(25)
                        for component in segment.evaluate(
                            segment.start_s + segment.duration_s * i / 24
                        ).position_ref_world_m
                    ],
                }
            reference = self._display_reference
        curves = nav.curve_commits if nav is not None else 0
        commits = nav.rolling_commits if nav is not None else 0
        return {
            "schema": "quadcontrol.rolling-display.v2",
            "model": "OBSERVED_FUTURE_JOIN_PROCESS_V1" if self.async_rolling else
            "OBSERVED_CURVE_SPEED_100_EXPERIMENT_V1" if self.curve_speed_100 else MODEL,
            "authority": "REFERENCE_PLANNING_ONLY", "preset_only": True,
            "attempts": nav.rolling_attempts if nav is not None else 0,
            "commits": commits, "curve_commits": curves, "straight_commits": commits - curves,
            "reference_speed_mps": 1.0 if self.curve_speed_100 else .15,
            "status": status, "selected_reference": reference,
        }

    def run(self, *, on_sample, output_folder: Path) -> dict:
        # Fresh mission/map/coordinator/estimator/controller for every new run.
        protocol, case = copy.deepcopy((self.protocol, self.case))
        try:
            if self.curve_speed_100:
                from navigation.curve_viewer_runtime import ViewerRunwayMission
                if self.prepared_state_imu:
                    from navigation.prepared_viewer_runtime import PreparedViewerRunwayMission
                    ViewerRunwayMission = PreparedViewerRunwayMission
                if self.reuse_depth_crosses:
                    from navigation.reused_viewer_runtime import ReusedDepthViewerMission
                    ViewerRunwayMission = ReusedDepthViewerMission
                if self.prepared_inertia:
                    from navigation.inertia_viewer_runtime import InertiaViewerMission
                    ViewerRunwayMission = InertiaViewerMission
                mission_tier, options = self.speed_spec, {}
                if self.async_rolling:
                    from navigation.async_curve_mission import AsyncCurveMission
                    ViewerRunwayMission = AsyncCurveMission
                    mission_tier = copy.deepcopy(self.speed_spec)
                    mission_tier["protocol_id"] = self.async_spec["protocol_id"]
                    options = {"async_settings": self.async_spec["settings"], "role": "nominal"}
                root = Path(__file__).resolve().parents[1]
                load = lambda name: json.loads((root / "configs/autonomy" / name).read_bytes())
                mission = ViewerRunwayMission(
                    mission_tier, mission_tier["tasks"][0], load("phase2_truth_navigation.json"),
                    load("continuous_curve_v1.json"),
                    load("curve_forward_v1.json") | load("curve_braking_sight_v1.json"),
                    **options,
                )
            elif self.rolling_curve:
                from navigation.curve_mission import CurveMission

                mission = CurveMission("nominal")
            elif self.rolling_straight:
                from navigation.rolling_forest import RollingForestMission

                mission = RollingForestMission("nominal")
            else:
                mission = OperatorMission(protocol, case, self.task, self.source_request_id) \
                    if self.operator_task is not None else make_mission(protocol, case)
            self.mission = mission
            if self.screened_clearance:
                from navigation.screened_clearance import MODEL, ScreenedContinuousAudit

                mission.audit = ScreenedContinuousAudit(mission.world)
                mission.protocol["clearance_audit_execution"] = MODEL
            return run_scenario(
                mission.case["id"] if self.operator_task is not None or self.rolling_straight
                or self.rolling_curve
                else self.case_id,
                estimated=True,
                mission=mission,
                output_root=output_folder,
                measurement_noise=protocol["measurement_noise"],
                on_sample=on_sample,
            )
        except Exception as error:
            # The formal runner preserves its own failure before propagating.
            # Keep the display service alive, holding the last committed state.
            paths = list(output_folder.glob("*-nav-*/manifest.json"))
            result = {"status": "FAILED", "reason": repr(error), "manifest": None}
            if len(paths) == 1:
                manifest = json.loads(paths[0].read_text(encoding="utf-8"))
                result.update(
                    status="FAILED", reason=manifest["reason"], manifest=str(paths[0])
                )
            return result
