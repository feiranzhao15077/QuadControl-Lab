"""Simulated secondary position sensor; truth is confined to this sensor boundary."""

import numpy as np

from core.contracts.navigation_measurement import PositionFix
from estimation.navigation.recovery import BACKUP_SOURCE


class SimulatedBackupPosition:
    def __init__(self, settings):
        self.settings = dict(settings)
        self.rng = np.random.Generator(np.random.PCG64(settings["backup_seed"]))

    def sample(self, time_s, sensor_position_world_m):
        noise = self.rng.normal(0.0, self.settings["backup_position_std_m"], 3)
        dropout_start = self.settings.get("backup_dropout_start_s")
        dropped = dropout_start is not None and time_s >= dropout_start - 1e-12
        fix = (
            None
            if dropped
            else PositionFix(time_s, sensor_position_world_m + noise, source=BACKUP_SOURCE)
        )
        return fix, {
            "time_s": time_s,
            "source": BACKUP_SOURCE,
            "dropped": dropped,
            "position_enu_m": fix.position_enu_m.tolist() if fix else None,
        }
