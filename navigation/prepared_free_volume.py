"""Prepared calibration constants for the frozen exact beam-volume algebra."""

import numpy as np


class PreparedBeamVolume:
    def __init__(self, ul, uh, vl, vh):
        self.ul, self.uh, self.vl, self.vh = ul, uh, vl, vh
        self.u_edges, self.v_edges = (ul, uh), (vl, vh)
        self.u_squared = tuple(1 + u * u for u in self.u_edges)
        self.v_squared = tuple(1 + v * v for v in self.v_edges)
        self.corner_denominators = tuple(
            tuple(np.sqrt(1 + u * u + v * v) for v in self.v_edges) for u in self.u_edges
        )
        self.fov = (
            (float(ul.min()), float(uh.max())),
            (float(vl.min()), float(vh.max())),
        )
        self.fov_norms = tuple((np.sqrt(1 + lo * lo), np.sqrt(1 + hi * hi))
                               for lo, hi in self.fov)

    def cone_support(self, points, bins=None):
        ul, uh, vl, vh = (self.ul, self.uh, self.vl, self.vh)
        edges, v_edges = self.u_edges, self.v_edges
        u_squared, v_squared = self.u_squared, self.v_squared
        denominators = self.corner_denominators
        if bins is not None:
            ul, uh, vl, vh = (bound[bins] for bound in (ul, uh, vl, vh))
            edges, v_edges = (ul, uh), (vl, vh)
            u_squared = tuple(bound[bins] for bound in u_squared)
            v_squared = tuple(bound[bins] for bound in v_squared)
            denominators = tuple(tuple(bound[bins] for bound in row) for row in denominators)
        x, y, z = (points[:, axis, None] for axis in range(3))
        best = np.full((len(points), len(ul)), -np.inf)
        for i, u in enumerate(edges):
            for j, v in enumerate(v_edges):
                best = np.maximum(best, (x + y * u + z * v) / denominators[i][j])
            a = x + y * u
            v = np.clip(z * u_squared[i] / np.where(a > 0, a, 1), vl, vh)
            best = np.maximum(best, np.where(a > 0, (a + z * v) / np.sqrt(u_squared[i] + v * v), -np.inf))
        for i, v in enumerate(v_edges):
            a = x + z * v
            u = np.clip(y * v_squared[i] / np.where(a > 0, a, 1), ul, uh)
            best = np.maximum(best, np.where(a > 0, (a + y * u) / np.sqrt(1 + u * u + v * v), -np.inf))
        u = y / np.where(x > 0, x, 1)
        v = z / np.where(x > 0, x, 1)
        norm = np.linalg.norm(points, axis=1)[:, None]
        interior = ((x > 0) & (u >= ul) & (u <= uh)
                    & (v >= vl) & (v <= vh))
        return np.minimum(norm, np.maximum(best, np.where(interior, norm, -np.inf))) + 1e-12

    def balls_in_view(self, points, radii, radial_bounds):
        x, y, z = points.T
        guard = radii + 1e-9
        inside = x > guard
        for coordinate, (lower, upper), (lo_norm, hi_norm) in zip((y, z), self.fov, self.fov_norms, strict=True):
            inside &= coordinate - lower * x > guard * lo_norm
            inside &= upper * x - coordinate > guard * hi_norm
        indices = np.flatnonzero(inside)
        accepted = np.zeros(len(points), dtype=bool)
        if not len(indices):
            return accepted
        center = points[indices]
        norm2 = np.sum(center * center, axis=1)[:, None]
        # The frozen support is min(norm, ...) + 1e-12. With L at least
        # that maximum, the original unsafe-tail distance is bounded below
        # by the identical expression evaluated at that maximum support.
        maximum_support = np.linalg.norm(center, axis=1)[:, None] + 1e-12
        limits = radial_bounds[None, :]
        lower_distance2 = norm2 + limits * limits - 2 * limits * maximum_support
        safe = ((limits >= maximum_support)
                & (lower_distance2 > guard[indices, None] ** 2))
        bins = np.flatnonzero(~safe.all(axis=0))
        if not len(bins):
            accepted[indices] = True
            return accepted
        h = self.cone_support(center, bins)
        radial = np.maximum(radial_bounds[None, bins], h)
        distance2 = norm2 + radial * radial - 2 * radial * h
        accepted[indices] = np.all(distance2 > guard[indices, None] ** 2, axis=1)
        return accepted
