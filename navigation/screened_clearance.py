"""Optional conservative broad phase; legacy exact distances and gates are retained."""

from __future__ import annotations

import math

import numpy as np

from navigation.world import ContinuousAudit, segment_box_distance

MODEL = "SCREENED_EXACT_CLEARANCE_V1"


class SegmentBoxIndex:
    """Screen with an L-infinity lower bound, then use the unchanged exact solver."""

    def __init__(self, boxes):
        self.boxes = tuple(boxes)
        self.low = np.asarray([box.low for box in self.boxes], dtype=float).reshape(-1, 3)
        self.high = np.asarray([box.high for box in self.boxes], dtype=float).reshape(-1, 3)
        self.low.setflags(write=False)
        self.high.setflags(write=False)
        self.scale = max(1.0, float(np.max(np.abs(self.low), initial=0)),
                         float(np.max(np.abs(self.high), initial=0)))

    def minimum(self, start, end):
        if not self.boxes:
            return math.inf
        scale = max(self.scale, float(np.max(np.abs(start))), float(np.max(np.abs(end))))
        # Retain the legacy path outside the finite, moderate-coordinate envelope.
        if not math.isfinite(scale) or scale > 1e6:
            return min(segment_box_distance(start, end, box) for box in self.boxes)
        lower = np.maximum(
            np.maximum(self.low - np.maximum(start, end), np.minimum(start, end) - self.high),
            0.0,
        ).max(axis=1)
        # Coordinate subtraction and the legacy solver both round. Keep near ties.
        guard = 64 * math.ulp(scale)
        best = math.inf
        for index in np.argsort(lower, kind="stable"):
            if lower[index] > best + guard:
                break
            best = min(best, segment_box_distance(start, end, self.boxes[index]))
        return best


class ScreenedContinuousAudit(ContinuousAudit):
    """Same RK4 chord certificate; only the exact obstacle-minimum search changes.

    The historical world.py bytes stay pinned by recovery protocols. Braking uses
    that entire legacy implementation. Nominal arithmetic below is mirrored from
    its committed method and tested against it, including full-flight CSV bytes.
    """

    def __init__(self, world, braking=None):
        super().__init__(world, braking)
        self.index = SegmentBoxIndex(world.boxes)

    def committed(self, step, vector, dt):
        if self.braking is not None:
            return super().committed(step, vector, dt)
        if len(self.stages) != 4:
            raise RuntimeError("Continuous audit requires the four unchanged RK4 stages")
        if self.index.boxes is not self.world.boxes:
            self.index = SegmentBoxIndex(self.world.boxes)
        start, end = self.start, vector[:3]
        chord = end - start
        bound = max(
            float(np.linalg.norm((dt * self.stages[0] - chord) / 3)),
            float(np.linalg.norm((chord - dt * self.stages[3]) / 3)),
        )
        self.stages.clear()
        obstacle_distance = self.index.minimum(start, end)
        boundary_distance = min(
            *(min(start[a], end[a]) - self.world.low[a] for a in (0, 1)),
            *(self.world.high[a] - max(start[a], end[a]) for a in range(3)),
        )
        clearance = min(obstacle_distance, boundary_distance) - self.world.radius - bound
        self.minimum = min(self.minimum, clearance)
        self.maximum_curve_bound = max(self.maximum_curve_bound, bound)
        self.intervals += 1
        self.collisions += int(clearance <= 0)
        self.violations += int(clearance < self.world.clearance - 1e-12)
        if self.violations:
            raise RuntimeError(f"Continuous clearance violation: {clearance} m at step {step}")
        return clearance, bound
