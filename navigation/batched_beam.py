"""Same active-constraint arithmetic, grouped across pixel/box pairs in one frame."""

import numpy as np

from navigation.beam_volume import FEASIBILITY_TOLERANCE, PAIRS, TRIPLES, _cross_three

MODEL = "BATCHED_PIXEL_BOX_CLIP_V1"
MAX_PAIRS = 256


def batched_minimum_radius(rotation, origin, low, high, ul, uh, vl, vh, guard_m=1e-6):
    """Low/high have one row per pixel/box pair; temporary storage is bounded."""
    count = len(ul)
    result = np.empty(count)
    inside = (high - origin >= -FEASIBILITY_TOLERANCE).all(axis=1) & (
        origin - low >= -FEASIBILITY_TOLERANCE
    ).all(axis=1)
    result[inside] = np.maximum(0.0, -guard_m)
    pending = np.flatnonzero(~inside)
    for start in range(0, len(pending), MAX_PAIRS):
        index = pending[start : start + MAX_PAIRS]
        result[index] = _batch(
            rotation,
            origin,
            low[index],
            high[index],
            ul[index],
            uh[index],
            vl[index],
            vh[index],
            guard_m,
        )
    return result


def _batch(rotation, origin, low, high, ul, uh, vl, vh, guard_m=1e-6):
    count = len(ul)
    if not count:
        return np.empty(0)
    b = np.zeros((count, 11))
    b[:, :3] = np.asarray(high) - origin
    b[:, 3:6] = origin - np.asarray(low)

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
        inside = (projection - b[beam, :3] <= FEASIBILITY_TOLERANCE).all(axis=1) & (
            -projection - b[beam, 3:6] <= FEASIBILITY_TOLERANCE
        ).all(axis=1)
        if not np.any(inside):
            return
        beam, candidate, selected = beam[inside], candidate[inside], selected[inside]
        residual = np.einsum("nci,nji->ncj", selected, a[beam, 6:])[:, 0]
        feasible = (residual <= FEASIBILITY_TOLERANCE).all(axis=1)
        np.minimum.at(best, beam[feasible], norm[beam[feasible], candidate[feasible]])

    aa = np.sum(a[0, :6] * a[0, :6], axis=1)
    admit(a[:, :6] * (b[:, :6] / aa)[:, :, None], np.ones(aa.shape, dtype=bool))
    x, y = a[:, PAIRS[:, 0]], a[:, PAIRS[:, 1]]
    bx, by = b[:, PAIRS[:, 0]], b[:, PAIRS[:, 1]]
    xx, yy, xy = np.sum(x * x, axis=2), np.sum(y * y, axis=2), np.sum(x * y, axis=2)
    det = np.sum(_cross_three(x, y) ** 2, axis=2)
    independent = np.abs(det) > 1e-28
    safe = np.where(independent, det, 1.0)
    cx, cy = (bx * yy - by * xy) / safe, (by * xx - bx * xy) / safe
    admit(cx[:, :, None] * x + cy[:, :, None] * y, independent)
    x, y, z = (a[:, TRIPLES[:, i]] for i in range(3))
    bx, by, bz = (b[:, TRIPLES[:, i], None] for i in range(3))
    yz, zx, xy = _cross_three(y, z), _cross_three(z, x), _cross_three(x, y)
    det = np.sum(x * yz, axis=2)
    independent = np.abs(det) > 1e-14
    points = (bx * yz + by * zx + bz * xy) / np.where(independent, det, 1.0)[:, :, None]
    admit(points, independent)
    # A one-micrometre pessimistic arithmetic guard, not measurement noise.
    return np.maximum(0.0, best - guard_m)
