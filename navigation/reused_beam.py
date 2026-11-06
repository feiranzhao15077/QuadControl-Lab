"""Reuse identical directed plane crosses; retain original contraction/order/tests."""

import numpy as np

from navigation.beam_volume import FEASIBILITY_TOLERANCE, PAIRS, TRIPLES, _cross_three

MODEL = "REUSED_DIRECTED_PLANE_CROSSES_V1"

_directed = sorted(
    set(map(tuple, PAIRS)) | {pair for i, j, k in TRIPLES for pair in ((j, k), (k, i), (i, j))}
)
_lookup = {pair: i for i, pair in enumerate(_directed)}


def _indices(values):
    array = np.asarray(values, dtype=np.intp)
    return np.frombuffer(array.tobytes(), dtype=np.intp).reshape(array.shape)


DIRECTED = _indices(_directed)
PAIR_CROSS = _indices([_lookup[tuple(pair)] for pair in PAIRS])
TRIPLE_CROSS = _indices([[_lookup[j, k], _lookup[k, i], _lookup[i, j]] for i, j, k in TRIPLES])
del _directed, _lookup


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
        inside = (projection - b[:3] <= FEASIBILITY_TOLERANCE).all(axis=1) & (
            -projection - b[3:6] <= FEASIBILITY_TOLERANCE
        ).all(axis=1)
        if not np.any(inside):
            return
        beam, candidate, selected = beam[inside], candidate[inside], selected[inside]
        residual = np.einsum("nci,nji->ncj", selected, a[beam, 6:])[:, 0]
        feasible = (residual <= FEASIBILITY_TOLERANCE).all(axis=1)
        np.minimum.at(best, beam[feasible], norm[beam[feasible], candidate[feasible]])

    # Each directed cross and each normal's squared length is evaluated once.
    # Reverse crosses are computed directly too, preserving signed-zero arithmetic.
    crosses = _cross_three(a[:, DIRECTED[:, 0]], a[:, DIRECTED[:, 1]])
    squared = np.sum(a * a, axis=2)
    aa = squared[0, :6]
    admit(a[:, :6] * (b[:6] / aa)[:, None], np.ones(aa.shape, dtype=bool))
    x, y = a[:, PAIRS[:, 0]], a[:, PAIRS[:, 1]]
    bx, by = b[PAIRS[:, 0]], b[PAIRS[:, 1]]
    xx, yy = squared[:, PAIRS[:, 0]], squared[:, PAIRS[:, 1]]
    xy = np.sum(x * y, axis=2)
    det = np.sum(crosses[:, PAIR_CROSS] ** 2, axis=2)
    independent = np.abs(det) > 1e-28
    safe = np.where(independent, det, 1.0)
    cx, cy = (bx * yy - by * xy) / safe, (by * xx - bx * xy) / safe
    admit(cx[:, :, None] * x + cy[:, :, None] * y, independent)
    x = a[:, TRIPLES[:, 0]]
    bx, by, bz = (b[TRIPLES[:, i], None] for i in range(3))
    yz, zx, xy = (crosses[:, TRIPLE_CROSS[:, i]] for i in range(3))
    det = np.sum(x * yz, axis=2)
    independent = np.abs(det) > 1e-14
    points = (bx * yz + by * zx + bz * xy) / np.where(independent, det, 1.0)[:, :, None]
    admit(points, independent)
    # A one-micrometre pessimistic arithmetic guard, not measurement noise.
    return np.maximum(0.0, best - guard_m)
