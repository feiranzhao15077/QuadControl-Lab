"""Conservative query screening around the frozen observation-only map."""

from functools import lru_cache

import numpy as np

from navigation.observed_map import ObservedMap
from navigation.world import intersects


class ScreenedObservedMap(ObservedMap):
    def __init__(self, protocol):
        super().__init__(protocol)
        self._line_geometry = None
        self._line_blocked = None
        self._projection = None
        self._query_views = None

    def line_free(self, start, end):
        if not self.flight_inside(start) or not self.flight_inside(end):
            return False
        if (self._line_geometry is None or self._line_geometry[0] is not self.boxes
                or self._line_geometry[1] != self.inflation):
            boxes, inflation = self.boxes, self.inflation

            @lru_cache(maxsize=4096)
            def blocked(a, b):
                return any(intersects(a, b, box, inflation) for box in boxes)

            self._line_geometry = boxes, inflation
            self._line_blocked = blocked
        # Keep directed keys, including the two distinct floating-point slab evaluations.
        return not self._line_blocked(tuple(start), tuple(end))

    @property
    def evidence_views(self):
        return self._query_views if self._query_views is not None else super().evidence_views

    def _screen_views(self, lo, hi):
        views = tuple(super().evidence_views)
        if not views or not np.all(np.abs(np.r_[lo, hi]) <= 1e3):
            return views
        cached = self._projection
        if (cached is None or len(views) != len(cached[0])
                or any(a is not b for a, b in zip(views, cached[0]))):
            rotations = np.array([view.rotation for view in views])
            origins = np.array([view.origin for view in views])
            forward, left, up = rotations.transpose(2, 0, 1)
            normals = np.stack((forward,
                                left - self.ul.min() * forward,
                                self.uh.max() * forward - left,
                                up - self.vl.min() * forward,
                                self.vh.max() * forward - up), axis=1)
            radial = np.array([view.packet.free_radius_m.max() for view in views])
            cached = self._projection = (views, origins, normals, np.abs(normals), radial)
        _, origins, normals, absolute, radial = cached
        if not np.all(np.abs(origins) <= 1e3):
            return views
        center, extent = (lo + hi) / 2, (hi - lo) / 2
        # A whole query box beyond a frustum halfspace or radial maximum has
        # neither an admissible corner box nor an admissible enclosing ball.
        # Both exact coverage paths require their center to lie within the view.
        support = ((normals * (center - origins)[:, None, :]).sum(axis=2)
                   + (absolute * extent).sum(axis=2))
        gap = np.maximum(np.maximum(lo - origins, origins - hi), 0.)
        guard = 1e-8
        possible = (~np.any(support < -guard, axis=1)
                    & ~(np.linalg.norm(gap, axis=1) > radial + guard))
        return tuple(view for view, keep in zip(views, possible, strict=True) if keep)

    def _covered(self, low, high):
        if not len(low):
            return super()._covered(low, high)
        self._query_views = self._screen_views(low.min(axis=0), high.max(axis=0))
        try:
            return super()._covered(low, high)
        finally:
            # Provenance and subsequent queries see every original scan packet.
            self._query_views = None
