"""Independent list/time-domain oracle, separate from runtime heap/tick scheduling."""

from dataclasses import replace


class ReferenceTransport:
    def __init__(self, config):
        assert config["model"] == "POSITION_TRANSPORT_V1"
        self.config, self.queue = dict(config), []

    def apply(self, packet):
        cfg, now, fix = self.config, packet.imu.time_s, packet.position
        def record(value):
            return None if value is None else dict(time_s=value.time_s,
                                                   position_enu_m=value.position_enu_m.tolist(),
                                                   source=value.source)
        drop = bool(fix is not None and cfg["mode"] == "BURST_DROP"
                    and cfg["start_s"] - 1e-10 <= now
                    < cfg["start_s"] + cfg["drop_duration_s"] - 1e-10)
        if fix is not None and not drop:
            delay = cfg["delay_s"] if cfg["mode"] == "DELAY_AFTER" and now >= cfg["start_s"] - 1e-10 else 0
            self.queue.append((now + delay, fix))
        ready = [item for item in self.queue if item[0] <= now + 1e-10]
        assert len(ready) <= 1
        delivered = ready[0][1] if ready else None
        self.queue = [item for item in self.queue if item[0] > now + 1e-10]
        return replace(packet, position=delivered), dict(
            time_s=now, generated=record(fix), dropped=drop, delivered=record(delivered),
            pending=len(self.queue),
        )
