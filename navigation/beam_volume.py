"""Euclidean projection onto a closed pixel cone intersected with a world box."""

from itertools import combinations

import numpy as np

PAIRS = np.array(list(combinations(range(11), 2)))
TRIPLES = np.array(list(combinations(range(11), 3)))


def clipped_minimum_radius(rotation, origin, low, high, ul, uh, vl, vh, guard_m=1e-6):
    count = len(ul)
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

    # In R^3 the projection has at most three independent active constraints.
    # Enumerate faces, edges and vertices; no optimizer or initialization guess.
    def admit(points, independent):
        nonlocal best
        residual = np.einsum("nci,nji->ncj", points, a) - b[:, None, :]
        feasible = independent & np.all(residual <= 1e-9, axis=2)
        norm = np.linalg.norm(points, axis=2)
        best = np.minimum(best, np.min(np.where(feasible, norm, np.inf), axis=1))

    aa = np.sum(a * a, axis=2)
    admit(a * (b / aa)[:, :, None], np.ones_like(b, dtype=bool))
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
    best = np.where(np.all(b >= 0, axis=1), 0.0, best)
    # A one-micrometre pessimistic arithmetic guard, not measurement noise.
    return np.maximum(0.0, best - guard_m)
