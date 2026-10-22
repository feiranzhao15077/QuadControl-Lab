"""Conservative Euclidean distance to the complement of a measured depth volume.

Each pixel certifies a closed angular cone up to a radial lower bound. A query
ball is free only when it lies inside the FOV and misses every unsafe cone tail.
No interpolation of center rays, occupancy assumptions, or truth geometry.
"""

import numpy as np


def cone_support(points, ul, uh, vl, vh):
    """max(dot(point, unit_direction)) over each rectangular forward cone.

    The maximum of (x+y*u+z*v)/sqrt(1+u*u+v*v) occurs in the
    interior, at a stationary point of an edge, or at a corner. Enumerate all.
    The result is an upper bound after a pessimistic arithmetic guard.
    """
    x, y, z = (points[:, a, None] for a in range(3))
    best = np.full((len(points), len(ul)), -np.inf)
    for u in (ul, uh):
        for v in (vl, vh):
            best = np.maximum(best, (x + y * u + z * v) / np.sqrt(1 + u * u + v * v))
        a = x + y * u
        v = np.clip(z * (1 + u * u) / np.where(a > 0, a, 1), vl, vh)
        best = np.maximum(best, np.where(a > 0, (a + z * v) / np.sqrt(1 + u * u + v * v), -np.inf))
    for v in (vl, vh):
        a = x + z * v
        u = np.clip(y * (1 + v * v) / np.where(a > 0, a, 1), ul, uh)
        best = np.maximum(best, np.where(a > 0, (a + y * u) / np.sqrt(1 + u * u + v * v), -np.inf))
    u = y / np.where(x > 0, x, 1)
    v = z / np.where(x > 0, x, 1)
    norm = np.linalg.norm(points, axis=1)[:, None]
    interior = (x > 0) & (u >= ul) & (u <= uh) & (v >= vl) & (v <= vh)
    return np.minimum(norm, np.maximum(best, np.where(interior, norm, -np.inf))) + 1e-12


def balls_in_view(points, radii, radial_bounds, ul, uh, vl, vh):
    """Certify complete balls inside one sensor frame's measured free volume.

    For direction d with support h, the nearest unsafe radius is max(L,h),
    where L is that pixel's radial bound. Its squared distance to point c is
    |c|^2+r^2-2*r*h. Taking all bins and the FOV complement is conservative.
    Radii already include the full Euclidean position/attitude error budget.
    """
    x, y, z = points.T
    guard = radii + 1e-9
    inside = x > guard
    for coordinate, lower, upper in (
        (y, float(ul.min()), float(uh.max())),
        (z, float(vl.min()), float(vh.max())),
    ):
        inside &= coordinate - lower * x > guard * np.sqrt(1 + lower * lower)
        inside &= upper * x - coordinate > guard * np.sqrt(1 + upper * upper)
    indices = np.flatnonzero(inside)
    accepted = np.zeros(len(points), dtype=bool)
    if not len(indices):
        return accepted
    center = points[indices]
    h = cone_support(center, ul, uh, vl, vh)
    radial = np.maximum(radial_bounds[None, :], h)
    distance2 = np.sum(center * center, axis=1)[:, None] + radial * radial - 2 * radial * h
    accepted[indices] = np.all(distance2 > guard[indices, None] ** 2, axis=1)
    return accepted
