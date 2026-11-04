"""A conservative broad phase around the frozen depth generator."""

import numpy as np

from core.contracts.depth_measurement import view_rotation
from core.state import QuadState
from navigation.depth import OCTANTS
from navigation.full_mission import SupportPlaneFilteredDepth


class ScreenedDepth(SupportPlaneFilteredDepth):
    def __init__(self, world, settings, extension):
        super().__init__(world, settings, extension)
        self.boxes = tuple(self._world.boxes)
        self.low = np.asarray([box.low for box in self.boxes], dtype=float).reshape(-1, 3)
        self.high = np.asarray([box.high for box in self.boxes], dtype=float).reshape(-1, 3)
        self.corners = self.low[:, None, :] + OCTANTS * (self.high - self.low)[:, None, :]
        self.screenable = bool(np.all(np.abs(self.corners) <= 1e3))

    def sample(self, step, committed):
        state = QuadState.from_vector(committed.vector)
        origin = state.position_world_m
        # Large or nonfinite geometry uses the frozen path without screening.
        if not (self.screenable and np.all(np.abs(origin) <= 1e3)):
            return super().sample(step, committed)
        view = self.count % 6
        pattern = self.settings.get("scan_roll_pattern_deg", [0.])
        roll = float(np.deg2rad(pattern[(self.count // 6) % len(pattern)]))
        forward = (state.rotation_wb @ view_rotation(view, roll))[:, 0]
        guard = 1e-8
        gap = np.maximum(np.maximum(self.low - origin, origin - self.high), 0.)
        in_range = np.linalg.norm(gap, axis=1) <= self.settings["range_m"] + guard
        in_front = np.max((self.corners - origin) @ forward, axis=1) >= -guard
        # A box outside the range cannot shorten any ray or free radius. A box
        # wholly behind the camera cannot intersect a positive forward ray.
        # Keep original ordering for every remaining hit and tie.
        selected = tuple(self.boxes[i] for i in np.flatnonzero(in_range & in_front))
        self._world.boxes = selected
        try:
            return super().sample(step, committed)
        finally:
            self._world.boxes = self.boxes
