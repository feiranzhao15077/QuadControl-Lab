"""Position-only transport after noise generation; never retimestamps a fix."""

import heapq
import math
from dataclasses import replace


def fix_record(fix):
    return None if fix is None else dict(time_s=fix.time_s,
                                         position_enu_m=fix.position_enu_m.tolist(),
                                         source=fix.source)


class PositionTransport:
    def __init__(self, config, period_s=0.005):
        fields = {"model", "mode", "start_s", "drop_duration_s", "delay_s"}
        if set(config) != fields or config["model"] != "POSITION_TRANSPORT_V1":
            raise ValueError("Unknown position transport model/fields")
        if config["mode"] not in {"PASSTHROUGH", "BURST_DROP", "DELAY_AFTER"}:
            raise ValueError("Unknown position transport mode")
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError("Invalid transport period")
        self.period = period_s
        for key in ("start_s", "drop_duration_s", "delay_s"):
            value = config[key]
            if isinstance(value, bool) or not math.isfinite(value) or value < 0:
                raise ValueError("Transport timing must be finite and nonnegative")
            if abs(value / period_s - round(value / period_s)) > 1e-9:
                raise ValueError("Transport timing must align with IMU boundaries")
        mode = config["mode"]
        if ((mode != "BURST_DROP" and config["drop_duration_s"] != 0)
                or (mode != "DELAY_AFTER" and config["delay_s"] != 0)
                or (mode == "BURST_DROP" and config["drop_duration_s"] <= 0)
                or (mode == "DELAY_AFTER" and config["delay_s"] <= 0)
                or (mode != "PASSTHROUGH" and config["start_s"] < period_s)):
            raise ValueError("Inconsistent transport timing")
        self.config = dict(config)
        self.start = round(config["start_s"] / period_s)
        self.duration = round(config["drop_duration_s"] / period_s)
        self.delay = round(config["delay_s"] / period_s)
        self.pending = []
        self.last_tick = -1

    def apply(self, packet):
        tick = round(packet.imu.time_s / self.period)
        if tick != self.last_tick + 1 or abs(tick * self.period - packet.imu.time_s) > 1e-10:
            raise ValueError("Transport requires each ordered IMU packet")
        self.last_tick = tick
        fix = packet.position
        if fix is not None and fix.time_s != packet.imu.time_s:
            raise ValueError("Transport input must retain generation timestamp")
        mode = self.config["mode"]
        dropped = fix is not None and mode == "BURST_DROP" and self.start <= tick < self.start + self.duration
        if fix is not None and not dropped:
            due = tick + (self.delay if mode == "DELAY_AFTER" and tick >= self.start else 0)
            heapq.heappush(self.pending, (due, fix.time_s, fix))
        delivered = None
        if self.pending and self.pending[0][0] <= tick:
            delivered = heapq.heappop(self.pending)[2]
        if self.pending and self.pending[0][0] <= tick:
            raise ValueError("Multiple due fixes cannot be silently merged")
        result = packet if delivered is fix else replace(packet, position=delivered)
        return result, dict(time_s=packet.imu.time_s, generated=fix_record(fix),
                            dropped=bool(dropped), delivered=fix_record(delivered),
                            pending=len(self.pending))
