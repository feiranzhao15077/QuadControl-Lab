"""Compose the existing continuous curve, depth and stop stack for a speed tier."""

from collections import deque

from navigation.braking_sight import LimitedFrontCamera
from navigation.curve_mission import CurveMission
from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.forward_curve import SOURCE, ForwardCurveMission
from navigation.full_mission import FullMission
from navigation.guarded_forest_development import configuration
from navigation.online import NavigationRejected
from navigation.runtime_curve import PreparedCurveNavigator
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL, ScreenedContinuousAudit
from navigation.screened_depth import ScreenedDepth
from navigation.screened_observed_map import ScreenedObservedMap


class SpeedCurveMission(ForwardCurveMission):
    def __init__(self, tier, task, base, continuous, sight):
        _, _, protocol, case = configuration(tier["base_case_id"])
        case = {**case, "id": task["id"]}
        if task["layout"] == "open":
            case.update(start_m=tier["open_start_enu_m"], goal_m=tier["open_goal_enu_m"], obstacles=[])
        elif task["layout"] != "sparse":
            raise ValueError("Unknown speed-tier layout")
        protocol["reference_limit_overrides"]["speed_mps"] = tier["reference_speed_mps"]
        protocol.update(protocol_id=tier["protocol_id"], reachable=[case], curve_speed_experiment=task)
        if task["layout"] == "open":
            FullMission.__init__(self, case, protocol, True, base)
        else:
            forest, _, _ = forest_configuration(protocol["guarded_forest"]["level"])
            ForestMission.__init__(self, forest, protocol, case, True, base)

        self.role = "stale_depth" if task["inject_stale_depth"] else "nominal"
        self.fault_at = None
        camera_role = sight["roles"]["sight_nominal"]
        self.front = sight["front"]
        self.delay_s = camera_role["transport_delay_s"]
        self.stride = round(self.front["period_s"] / .001)
        if abs(self.stride * .001 - self.front["period_s"]) > 1e-12:
            raise ValueError("Forward period must align with the fixed plant step")
        sensor, extension = protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
        self.front_camera = LimitedFrontCamera(self.world, sensor, extension, self.front,
                                               free_radius_cap_m=camera_role["free_radius_cap_m"])
        if self.front_camera.config["range_m"] != sensor["range_m"]:
            raise ValueError("Forward and scanning camera range must share the pose margin")
        self.front_camera.sensor = ScreenedDepth(self.world, self.front_camera.config, extension)
        self.depth_sensor = ScreenedDepth(self.world, sensor, extension)
        self.front_pending, self.front_in_flight = None, deque()
        self.audit = ScreenedContinuousAudit(self.world)
        old = self.navigator
        self.navigator = PreparedCurveNavigator(
            old.protocol, case["start_m"], case["goal_m"], old.source, old.plan.limits,
            rolling=tier["rolling"], curve_settings=tier["rolling"], settings=continuous["settings"],
            stop_s=protocol["mission"]["stop_duration_s"], role="nominal", front=self.front,
            sight=sight["sight"], calibration_settings=self.front_camera.config,
        )
        self.navigator.map = ScreenedObservedMap(old.protocol)
        protocol.update(
            forward_experiment={"protocol_id": sight["protocol_id"], "role": "sight_nominal",
                                "transport_delay_s": self.delay_s, "settings": self.front,
                                "sensor_source": SOURCE},
            braking_sight=sight["sight"], depth_execution="RANGE_AND_FORWARD_HALFSPACE_SCREEN_V1",
            clearance_audit_execution=CLEARANCE_MODEL, plant_execution="SHARED_RK_STAGE_V3",
            reference_execution="PREPARED_CURVE_DERIVATIVES_V1",
            map_execution="SCREENED_OBSERVATION_QUERIES_V2",
        )
        self._scene(force=True)

    def transform_depth(self, step, packet):
        return CurveMission.transform_depth(self, step, packet)

    def finish(self):
        try:
            super().finish()
        except NavigationRejected as error:
            task = self.protocol["curve_speed_experiment"]
            if (task["layout"] != "open" or self.case["obstacles"]
                    or str(error) != "NO_OBSTACLE_DISCOVERED"):
                raise
