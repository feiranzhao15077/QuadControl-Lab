"""Explicit S-2 rotation view for ground contact; retain legacy admitted inputs."""

from navigation.ground import CompliantGround

MODEL = "EXPLICIT_UNIT_ATTITUDE_GROUND_VIEW_V1"


class UnitAttitudeGround(CompliantGround):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.normalized_views = 0
        self.maximum_raw_norm_error = 0.0
        self.first_normalized_view = None

    def _unit_view(self, state, *, time_s=None):
        # Use the unchanged C-13 threshold. Every previously admitted call takes
        # the original state and original equations, preserving its exact bits.
        if state.is_unit_quaternion():
            return state
        error = state.quaternion_norm_error
        normalized = state.normalised()
        self.normalized_views += 1
        self.maximum_raw_norm_error = max(self.maximum_raw_norm_error, error)
        if self.first_normalized_view is None:
            self.first_normalized_view = {
                "time_s": time_s,
                "raw_state": state.as_vector().tolist(),
                "raw_quaternion_norm_error": error,
                "view_quaternion_norm_error": normalized.quaternion_norm_error,
            }
        return normalized

    def contact(self, state):
        return super().contact(self._unit_view(state))

    def forces(self, *, state, time_s):
        if not self.definitely_airborne(state.position_world_m[2]):
            state = self._unit_view(state, time_s=time_s)
        return super().forces(state=state, time_s=time_s)

    def report(self):
        return {
            "model": MODEL,
            "normalized_consumer_views": self.normalized_views,
            "maximum_raw_quaternion_norm_error": self.maximum_raw_norm_error,
            "first_normalized_view": self.first_normalized_view,
            "raw_plant_and_integrator_states_modified": False,
            "policy": "ORIGINAL_C13_CHECK_THEN_EXPLICIT_S2_CONSUMER_VIEW_ONLY",
        }
