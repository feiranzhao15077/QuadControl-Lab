"""One bounded retry when the estimated tracking error returns to the gate."""

from math import hypot

from navigation.runtime_curve import PreparedCurveNavigator


class TrackingRetryNavigator(PreparedCurveNavigator):
    def __init__(self, *args, tracking_retry, **kwargs):
        super().__init__(*args, **kwargs)
        self.tracking_retry = tracking_retry
        self._pending_retry = None
        self._retry_started_at = None

    def control(self, step, state, source):
        if self._pending_retry is None:
            return super().control(step, state, source)
        previous, rejected_at = self._pending_retry
        segment, reference = self.plan.at(step.time_s)
        policy = self.tracking_retry
        if (segment is not previous
                or step.time_s - rejected_at > policy["window_s"] + 1e-10
                or segment.end_s - step.time_s < policy["minimum_remaining_s"]):
            self._pending_retry = None
        elif (source == self.source == "ESTIMATED"
              and step.time_s > rejected_at
              and hypot(*reference.velocity_ref_world_mps) >= policy["minimum_reference_speed_mps"]
              and hypot(*(state.position_world_m - reference.position_ref_world_m))
              <= self.settings["settled_error_m"]):
            self._pending_retry = None
            self._retry_started_at = rejected_at
            self.attempted_segment = None
            try:
                return super().control(step, state, source)
            finally:
                self._retry_started_at = None
        return super().control(step, state, source)

    def _try_roll(self, step, state, previous, reference, started):
        reason = super()._try_roll(step, state, previous, reference, started)
        if self._retry_started_at is not None:
            self.event({
                "kind": "tracking_retry", "time_s": step.time_s, "source": self.source,
                "first_rejected_at_s": self._retry_started_at,
                "segment_end_s": previous.end_s, "outcome": reason,
                "reference_position_enu_m": reference.position_ref_world_m.tolist(),
                "reference_speed_mps": hypot(*reference.velocity_ref_world_mps),
                "position_error_m": hypot(*(state.position_world_m - reference.position_ref_world_m)),
            })
        elif reason == "TRACKING_NOT_READY":
            self._pending_retry = previous, step.time_s
        return reason
