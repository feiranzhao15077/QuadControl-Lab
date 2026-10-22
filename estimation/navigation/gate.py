"""Full-state ESTIMATED consumer boundary; no access to plant or alternative source."""

from __future__ import annotations

from collections import Counter

from core.contracts import ControllerObservation, ObservationSource
from core.contracts.consumer_observation_adapter import ConsumerObservationAdapter
from core.contracts.observation import ConsumerObservationProfile
from estimation.navigation.filter import NavigationEstimateRejected


class EstimatedNavigationGate:
    def __init__(self, maximum_age_s: float, on_reject=None):
        self.maximum_age_s = maximum_age_s
        self.on_reject = on_reject
        self.accepted_sources = Counter()
        self.accepted_invalid = 0
        self.accepted_count = 0

    def accept(self, observation, step):
        try:
            if not isinstance(observation, ControllerObservation):
                raise NavigationEstimateRejected("Missing estimated navigation observation")
            if observation.source is not ObservationSource.ESTIMATED:
                raise NavigationEstimateRejected(
                    "Estimated navigation source is wrong; no truth fallback"
                )
            age = step.time_s - observation.timestamp
            if age < -1e-12 or age > self.maximum_age_s + 1e-12:
                raise NavigationEstimateRejected("Estimated navigation observation is stale")
            if observation.sample_index != step.step_index:
                raise NavigationEstimateRejected("Estimated navigation sample index is not current")
            adapted = ConsumerObservationAdapter.adapt(
                observation, ConsumerObservationProfile.FULL_STATE_OUTER_LOOP
            )
            if not adapted.accepted or adapted.state_view is None or not observation.validity:
                raise NavigationEstimateRejected("Estimated navigation fields are invalid")
            self.accepted_count += 1
            self.accepted_sources[observation.source.value] += 1
            self.accepted_invalid += int(not observation.validity)
            return adapted.state_view
        except Exception as error:
            if self.on_reject is not None:
                self.on_reject(
                    {
                        "kind": "observation_rejected",
                        "stage": "estimated_consumer",
                        "time_s": step.time_s,
                        "step_index": step.step_index,
                        "observed_source": getattr(observation, "source", None),
                        "reason": repr(error),
                    }
                )
            raise
