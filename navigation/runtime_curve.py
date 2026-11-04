"""Use the same approved curves with prepared immutable derivative control points."""

import numpy as np

from controllers.reference import PositionReference
from navigation.braking_sight import BrakingSightMission, BrakingSightNavigator
from navigation.curve_certificate import CurveSegment, evaluate, immutable
from navigation.screened_observed_map import ScreenedObservedMap


class PreparedCurve(CurveSegment):
    def __post_init__(self):
        super().__post_init__()
        parent = super()
        object.__setattr__(self, "_derivatives",
                           tuple(immutable(parent.derivative_controls(i)) for i in range(4)))

    def derivative_controls(self, order):
        if 0 <= order < len(self._derivatives):
            return self._derivatives[order]
        return super().derivative_controls(order)

    def evaluate(self, t):
        u = float(np.clip((t - self.start_s) / self.duration_s, 0, 1))
        position, velocity, acceleration = (evaluate(points, u) for points in self._derivatives[:3])
        return PositionReference(position_ref_world_m=position, velocity_ref_world_mps=velocity,
                                 acceleration_ref_world_mps2=acceleration, yaw_ref_rad=0.0)


class PreparedCurveNavigator(BrakingSightNavigator):
    def _try_roll(self, step, state, previous, reference, started):
        result = super()._try_roll(step, state, previous, reference, started)
        current = self.plan.current
        if result == "ACCEPTED" and isinstance(current, CurveSegment):
            prepared = PreparedCurve(current.start_s, current.duration_s, current.controls, current.phase)
            assert self.plan.segments[-2] is current
            self.plan.current = self.plan.segments[-2] = prepared
        return result


class RuntimeSightMission(BrakingSightMission):
    navigator_class = PreparedCurveNavigator

    def __init__(self, curve_spec, spec, role):
        super().__init__(curve_spec, spec, role)
        self.protocol["plant_execution"] = "SHARED_RK_STAGE_V3"
        self.protocol["reference_execution"] = "PREPARED_CURVE_DERIVATIVES_V1"


class ScreenedPlanningSightMission(RuntimeSightMission):
    def __init__(self, curve_spec, spec, role):
        super().__init__(curve_spec, spec, role)
        self.navigator.map = ScreenedObservedMap(self.navigator.protocol)
        self.protocol["map_execution"] = "SCREENED_OBSERVATION_QUERIES_V2"
