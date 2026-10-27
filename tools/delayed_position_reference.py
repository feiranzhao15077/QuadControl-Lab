"""Independent chronological window oracle, without runtime replay checkpoints.

Retains one anchor and a time-keyed measurement ledger. A delayed fix rebuilds
the whole ledger, including boundaries earlier than the corrected measurement.
The underlying, independently tested EKF mathematics are shared, not scheduling.
"""

from copy import deepcopy
from dataclasses import replace

from core.contracts import ObservationProviderStatus
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected


class ReferenceDelayedEstimator:
    def __init__(self, config):
        self.limit = config["delayed_position_fusion"]["maximum_delay_s"]
        self.engine = AidedInertialEstimator(config)
        self.ledger, self.states = {}, {}
        self.anchor = None
        self.fusion_record = None

    def __getattr__(self, name):
        return getattr(self.engine, name)

    def initialize(self, packet, *, stationary_prior):
        output = self.engine.initialize(packet, stationary_prior=stationary_prior)
        self.anchor = deepcopy(self.engine)
        return output

    def update(self, packet):
        self.fusion_record = None
        try:
            if self.engine.status is not ObservationProviderStatus.READY:
                raise NavigationEstimateRejected("Update requires READY estimator; no automatic recovery")
            self.engine._validate_packet(packet)
            now, fix = packet.imu.time_s, packet.position
            if fix is not None and fix.time_s != now:
                if fix.time_s <= self.engine.position_received_time:
                    raise NavigationEstimateRejected("Position aiding timestamp is stale or repeated")
                if now - fix.time_s > self.limit + 1e-12:
                    raise NavigationEstimateRejected("Position delay exceeds bounded replay horizon")
                source = self.ledger.get(fix.time_s)
                if source is None or source.position is not None:
                    raise NavigationEstimateRejected("Position sample has no unique retained IMU boundary")
                self.ledger[fix.time_s] = replace(source, position=fix)
                self.ledger[now] = replace(packet, position=None)
                self.engine = deepcopy(self.anchor)
                states, historical = {}, None
                for time_s, measurement in self.ledger.items():
                    output = self.engine.update(measurement)
                    states[time_s] = deepcopy(self.engine)
                    if time_s == fix.time_s:
                        historical = deepcopy(self.engine.innovation_records['position'])
                self.states = states
                self.engine.innovation_records['position'] = historical
                self.fusion_record = dict(
                    sample_time_s=fix.time_s, arrival_time_s=now, delay_s=now-fix.time_s,
                    replayed_intervals=sum(t >= fix.time_s for t in self.ledger),
                    accepted=historical['accepted'], nis=historical['nis'],
                    accepted_position_time_s=self.engine.position_time,
                )
            else:
                output = self.engine.update(packet)
                self.ledger[now] = packet
                self.states[now] = deepcopy(self.engine)
            for old in list(self.ledger):
                if now - old > self.limit + 1e-12:
                    self.anchor = self.states.pop(old)
                    del self.ledger[old]
            return output
        except Exception:
            self.engine.status = ObservationProviderStatus.INVALID
            raise
