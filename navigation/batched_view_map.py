"""Batch necessary FOV checks before the unchanged exact ball-volume proof."""

import numpy as np

from navigation.prepared_free_volume import PreparedBeamVolume
from navigation.observed_map import OCTANTS
from navigation.screened_observed_map import ScreenedObservedMap


class BatchedViewObservedMap(ScreenedObservedMap):
    def __init__(self, protocol):
        super().__init__(protocol)
        self._beam_volume = PreparedBeamVolume(self.ul, self.uh, self.vl, self.vh)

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
            remaining = np.flatnonzero(~covered)
            if not len(remaining):
                return covered
            # Batch the necessary FOV screen for all views. The original exact
            # ball proof still decides every survivor, including boundary cases.
            cameras = np.array([(center[remaining] - view.origin) @ view.rotation for view in views])
            if not len(views):
                return covered
            guard = radii[remaining] + 1e-9 - 1e-10
            x, y, z = cameras.transpose(2, 0, 1)
            eligible = (
                (x > guard)
                & (y - u_min * x > guard * np.sqrt(1 + u_min * u_min))
                & (u_max * x - y > guard * np.sqrt(1 + u_max * u_max))
                & (z - v_min * x > guard * np.sqrt(1 + v_min * v_min))
                & (v_max * x - z > guard * np.sqrt(1 + v_max * v_max))
            )
            for view, camera, possible in zip(views, cameras, eligible, strict=True):
                wanted = possible & ~covered[remaining]
                if not wanted.any():
                    continue
                indices = remaining[wanted]
                covered[indices] |= self._beam_volume.balls_in_view(
                    camera[wanted], radii[indices], view.packet.free_radius_m,
                )
        return covered
