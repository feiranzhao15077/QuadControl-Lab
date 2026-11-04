"""Conservative query screening around the frozen observation-only map."""

from functools import lru_cache

import numpy as np

from navigation.free_volume import balls_in_view
from navigation.observed_map import OCTANTS, ObservedMap
from navigation.world import intersects


class ScreenedObservedMap(ObservedMap):
    def __init__(self, protocol):
        super().__init__(protocol)
        self._line_geometry = None
        self._line_blocked = None
        self._projection = None

    def line_free(self, start, end):
        if not self.flight_inside(start) or not self.flight_inside(end):
            return False
        if (self._line_geometry is None or self._line_geometry[0] is not self.boxes
                or self._line_geometry[1] != self.inflation):
            boxes, inflation = self.boxes, self.inflation
            all_indices = frozenset(range(len(boxes)))
            expanded = tuple(tuple((box.low[axis] - inflation, box.high[axis] + inflation)
                                   for box in boxes) for axis in range(3))

            @lru_cache(maxsize=512)
            def parallel_candidates(axis, coordinate):
                return frozenset(i for i, (low, high) in enumerate(expanded[axis])
                                 if low <= coordinate <= high)

            @lru_cache(maxsize=4096)
            def blocked(a, b):
                candidates = all_indices
                for axis in range(3):
                    if abs(b[axis] - a[axis]) < 1e-15:
                        candidates = candidates & parallel_candidates(axis, a[axis])
                        if not candidates:
                            return False
                return any(intersects(a, b, boxes[i], inflation) for i in candidates)

            self._line_geometry = boxes, inflation
            self._line_blocked = blocked
        # Keep directed keys, including the two distinct floating-point slab evaluations.
        return not self._line_blocked(tuple(start), tuple(end))

    def _screen_views(self, lo, hi):
        views = tuple(super().evidence_views)
        if not views or not (np.maximum(np.abs(lo), np.abs(hi)) <= 1e3).all():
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
        views = self._screen_views(low.min(axis=0), high.max(axis=0))
        corners = low[:, None, :] + OCTANTS * (high - low)[:, None, :]
        covered = np.zeros(len(low), dtype=bool)
        if self.spheres:
            # The farthest corner combines the farthest endpoint on each axis.
            # Use the same constructed endpoints as the eight-corner test.
            centers, radii = zip(*self.spheres)
            farthest = np.maximum(np.abs(corners[:, 0, None] - centers),
                                  np.abs(corners[:, -1, None] - centers))
            covered = (np.linalg.norm(farthest, axis=2) <= np.asarray(radii) - 1e-10).any(axis=1)
        if self.volume_v2:
            for start, end in self.certified_capsules:
                # A capsule's coordinate envelope is necessary for all corners.
                r = self.radius + 1e-8
                indices = np.flatnonzero(~covered
                    & np.all(low >= np.minimum(start, end) - r, axis=1)
                    & np.all(high <= np.maximum(start, end) + r, axis=1))
                if not len(indices):
                    continue
                selected = corners[indices]
                delta = end - start
                squared = float(delta @ delta)
                t = (np.clip((selected - start) @ delta / squared, 0, 1)
                     if squared else np.zeros(selected.shape[:2]))
                distance = np.linalg.norm(selected - start - t[:, :, None] * delta, axis=2)
                covered[indices] |= np.max(distance, axis=1) < self.radius - 1e-10
        padded = (low[:, None, :] - self.margin
                  + OCTANTS * (high - low + 2*self.margin)[:, None, :])
        u_min, u_max, v_min, v_max = self.ul.min(), self.uh.max(), self.vl.min(), self.vh.max()
        for view in views:
            indices = np.flatnonzero(~covered)
            if not len(indices):
                break
            camera = (padded[indices] - view.origin) @ view.rotation
            forward = camera[:, :, 0]
            positive = (forward > 0).all(axis=1)
            if not positive.any():
                continue
            if not positive.all():
                indices, camera, forward = indices[positive], camera[positive], forward[positive]
            uv = camera[:, :, 1:] / np.maximum(forward[:, :, None], 1e-12)
            lower, upper = uv.min(axis=1), uv.max(axis=1)
            inside = ((lower[:, 0] >= u_min) & (upper[:, 0] <= u_max)
                      & (lower[:, 1] >= v_min) & (upper[:, 1] <= v_max))
            if not np.any(inside):
                continue
            lower, upper = lower[inside], upper[inside]
            touched = ((self.uh >= lower[:, 0, None]) & (self.ul <= upper[:, 0, None])
                       & (self.vh >= lower[:, 1, None]) & (self.vl <= upper[:, 1, None]))
            limit = np.min(np.where(touched, view.packet.free_radius_m, np.inf), axis=1)
            farthest = np.max(np.linalg.norm(camera[inside], axis=2), axis=1)
            covered[indices[inside]] |= farthest < limit - 1e-9
        if self.volume_v2:
            center = (low + high) / 2
            radii = np.linalg.norm(high - low, axis=1) / 2 + self.margin
            for view in views:
                indices = np.flatnonzero(~covered)
                if not len(indices):
                    break
                camera = (center[indices] - view.origin) @ view.rotation
                covered[indices] |= balls_in_view(camera, radii[indices], view.packet.free_radius_m,
                                                  self.ul, self.uh, self.vl, self.vh)
        return covered
