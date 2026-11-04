"""Euclidean projection onto a closed pixel cone intersected with a world box."""

from itertools import combinations

import numpy as np

# All five cone planes pass through the camera. Their intersections alone
# contribute only the origin, which is checked separately.
PAIRS = np.array([group for group in combinations(range(11), 2) if group[0] < 6])
TRIPLES = np.array([group for group in combinations(range(11), 3) if group[0] < 6])
FEASIBILITY_TOLERANCE = 1e-9


def _cross_three(left, right):
    x, y, z = left.transpose(2, 0, 1)
    rx, ry, rz = right.transpose(2, 0, 1)
    result = np.empty(left.shape)
    result[..., 0] = y * rz - z * ry
    result[..., 1] = z * rx - x * rz
    result[..., 2] = x * ry - y * rx
    return result


def clipped_minimum_radius(rotation, origin, low, high, ul, uh, vl, vh, guard_m=1e-6):
    count = len(ul)
    if not count:
        return np.empty(0)
    b = np.zeros(11)
    b[:3] = np.asarray(high) - origin
    b[3:6] = origin - np.asarray(low)
    if (b[:6] >= -FEASIBILITY_TOLERANCE).all():
        return np.full(count, np.maximum(0.0, -guard_m))

    a = np.zeros((count, 11, 3))
    a[:, :3] = rotation
    a[:, 3:6] = -rotation
    a[:, 6, 0], a[:, 6, 1] = ul, -1
    a[:, 7, 0], a[:, 7, 1] = -uh, 1
    a[:, 8, 0], a[:, 8, 2] = vl, -1
    a[:, 9, 0], a[:, 9, 2] = -vh, 1
    a[:, 10, 0] = -1
    best = np.full(count, np.inf)

    # In R^3 the projection has at most three independent active constraints.
    # Enumerate faces, edges and vertices; no optimizer or initialization guess.
    def admit(points, independent):
        norm = np.linalg.norm(points, axis=2)
        beam, candidate = np.nonzero(independent & (norm < best[:, None]))
        if not len(beam):
            return
        selected = points[beam, candidate, None, :]
        # Most candidate intersections miss the box. Evaluate the identical
        # residual contraction in two batches so only the survivors test the cone.
        projection = np.einsum("nci,ji->ncj", selected, rotation)[:, 0]
        inside = ((projection - b[:3] <= FEASIBILITY_TOLERANCE).all(axis=1)
                  & (-projection - b[3:6] <= FEASIBILITY_TOLERANCE).all(axis=1))
        if not np.any(inside):
            return
        beam, candidate, selected = beam[inside], candidate[inside], selected[inside]
        residual = np.einsum("nci,nji->ncj", selected, a[beam, 6:])[:, 0]
        feasible = (residual <= FEASIBILITY_TOLERANCE).all(axis=1)
        np.minimum.at(best, beam[feasible], norm[beam[feasible], candidate[feasible]])

    aa = np.sum(a[0, :6] * a[0, :6], axis=1)
    admit(a[:, :6] * (b[:6] / aa)[:, None], np.ones(aa.shape, dtype=bool))
    x, y = a[:, PAIRS[:, 0]], a[:, PAIRS[:, 1]]
    bx, by = b[PAIRS[:, 0]], b[PAIRS[:, 1]]
    xx, yy, xy = np.sum(x * x, axis=2), np.sum(y * y, axis=2), np.sum(x * y, axis=2)
    det = np.sum(_cross_three(x, y) ** 2, axis=2)
    independent = np.abs(det) > 1e-28
    safe = np.where(independent, det, 1.0)
    cx, cy = (bx * yy - by * xy) / safe, (by * xx - bx * xy) / safe
    admit(cx[:, :, None] * x + cy[:, :, None] * y, independent)
    x, y, z = (a[:, TRIPLES[:, i]] for i in range(3))
    bx, by, bz = (b[TRIPLES[:, i], None] for i in range(3))
    yz, zx, xy = _cross_three(y, z), _cross_three(z, x), _cross_three(x, y)
    det = np.sum(x * yz, axis=2)
    independent = np.abs(det) > 1e-14
    points = (bx * yz + by * zx + bz * xy) / np.where(
        independent, det, 1.0
    )[:, :, None]
    admit(points, independent)
    # A one-micrometre pessimistic arithmetic guard, not measurement noise.
    return np.maximum(0.0, best - guard_m)
