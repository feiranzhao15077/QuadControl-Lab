"""Euclidean projection onto a closed pixel cone intersected with a world box."""

from itertools import combinations

import numpy as np

# All five cone planes pass through the camera. Their intersections alone
# contribute only the origin, which is checked separately.
PAIRS = np.array([group for group in combinations(range(11), 2) if group[0] < 6])
TRIPLES = np.array([group for group in combinations(range(11), 3) if group[0] < 6])
FEASIBILITY_TOLERANCE = 1e-9


def clipped_minimum_radius(rotation, origin, low, high, ul, uh, vl, vh, guard_m=1e-6):
    count = len(ul)
    if not count:
        return np.empty(0)
    a = np.zeros((count, 11, 3))
    b = np.zeros((count, 11))
    a[:, :3] = rotation
    a[:, 3:6] = -rotation
    b[:, :3] = np.array(high) - origin
    b[:, 3:6] = origin - np.array(low)
    a[:, 6, 0], a[:, 6, 1] = ul, -1
    a[:, 7, 0], a[:, 7, 1] = -uh, 1
    a[:, 8, 0], a[:, 8, 2] = vl, -1
    a[:, 9, 0], a[:, 9, 2] = -vh, 1
    a[:, 10, 0] = -1
    best = np.full(count, np.inf)
    if (b[0, :6] >= -FEASIBILITY_TOLERANCE).all():
        return np.full(count, np.maximum(0.0, -guard_m))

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
        box_residual = np.einsum("nci,ji->ncj", selected, a[0, :6])[:, 0] - b[0, :6]
        inside = (box_residual <= FEASIBILITY_TOLERANCE).all(axis=1)
        beam, candidate, selected = beam[inside], candidate[inside], selected[inside]
        residual = np.einsum("nci,nji->ncj", selected, a[beam, 6:])[:, 0] - b[beam, 6:]
        feasible = (residual <= FEASIBILITY_TOLERANCE).all(axis=1)
        np.minimum.at(best, beam[feasible], norm[beam[feasible], candidate[feasible]])

    aa = np.sum(a[:, :6] * a[:, :6], axis=2)
    admit(a[:, :6] * (b[:, :6] / aa)[:, :, None], np.ones_like(aa, dtype=bool))
    x, y = a[:, PAIRS[:, 0]], a[:, PAIRS[:, 1]]
    bx, by = b[:, PAIRS[:, 0]], b[:, PAIRS[:, 1]]
    xx, yy, xy = np.sum(x * x, axis=2), np.sum(y * y, axis=2), np.sum(x * y, axis=2)
    det = np.sum(np.cross(x, y) ** 2, axis=2)
    independent = np.abs(det) > 1e-28
    safe = np.where(independent, det, 1.0)
    cx, cy = (bx * yy - by * xy) / safe, (by * xx - bx * xy) / safe
    admit(cx[:, :, None] * x + cy[:, :, None] * y, independent)
    x, y, z = (a[:, TRIPLES[:, i]] for i in range(3))
    bx, by, bz = (b[:, TRIPLES[:, i]] for i in range(3))
    yz, zx, xy = np.cross(y, z), np.cross(z, x), np.cross(x, y)
    det = np.sum(x * yz, axis=2)
    independent = np.abs(det) > 1e-14
    points = (bx[:, :, None] * yz + by[:, :, None] * zx + bz[:, :, None] * xy) / np.where(
        independent, det, 1.0
    )[:, :, None]
    admit(points, independent)
    # A one-micrometre pessimistic arithmetic guard, not measurement noise.
    return np.maximum(0.0, best - guard_m)
