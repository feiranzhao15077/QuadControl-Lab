"""Independent power-basis/tensor restriction and exact octree-partition verification."""

import hashlib
import json
import math

import numpy as np
from numpy.polynomial import Polynomial


def power_matrix(n):
    return np.array([[math.comb(n, i) * math.comb(n - i, k - i) * (-1) ** (k - i)
                      if k >= i else 0 for i in range(n + 1)] for k in range(n + 1)], float)


def bernstein_matrix(n):
    return np.array([[math.comb(i, k) / math.comb(n, k) if k <= i else 0
                      for k in range(n + 1)] for i in range(n + 1)])


def restrict_matrix(n, a, b):
    affine = np.array([[math.comb(k, j) * a ** (k - j) * (b - a)**j if j <= k else 0
                        for k in range(n + 1)] for j in range(n + 1)])
    return bernstein_matrix(n) @ affine @ power_matrix(n)


def polynomial_family(controls, duration, stop_s):
    position = [Polynomial(power_matrix(5) @ controls[:, a]) for a in range(3)]
    alpha = stop_s * np.array([0., .2, .4, .5, .5, .5])
    beta = stop_s**2 * np.array([0., 0., .05, 1 / 12, 1 / 12, 1 / 12])
    power = np.zeros((6, 6, 3))
    for i in range(6):
        for a in range(3):
            p = position[a]
            q = p + alpha[i] * p.deriv() / duration + beta[i] * p.deriv(2) / duration**2
            power[:len(q.coef), i, a] = q.coef
    return position, np.einsum("ij,jkd->ikd", bernstein_matrix(5), power)


def independent_family_bounds(net, stop_s):
    mu = np.array([restrict_matrix(5, k / 8, (k + 1) / 8) for k in range(8)])
    work = net.copy()
    result = {}
    for degree, name in zip((5, 4, 3), ("speed_mps", "acceleration_mps2", "jerk_mps3"),
                            strict=True):
        work = degree * (work[:, 1:] - work[:, :-1]) / stop_s
        mw = np.array([restrict_matrix(degree - 1, k / 8, (k + 1) / 8) for k in range(8)])
        patches = np.einsum("aij,jkd,blk->abild", mu, work, mw)
        result[name] = float(np.linalg.norm(patches, axis=-1).max())
    return result


def maximum_norm(polynomials):
    squared = sum((p * p for p in polynomials), Polynomial([0]))
    points = [0., 1.]
    for root in squared.deriv().roots():
        z = complex(root)
        if abs(z.imag) < 1e-9 and 0 < z.real < 1:
            points.append(z.real)
    return float(np.sqrt(max(max(float(squared(x)) for x in points), 0.)))


def verify(observed, proof, limits):
    assert proof["accepted"] and proof["reason"] == "FULL_VOLUME_COVERED"
    assert proof["model"] == "OBSERVED_BEZIER_BRAKE_FAMILY_AABB_V1"
    assert proof["map_revision"] == observed.revision
    assert proof["frame_sequences"] == [v.packet.sequence for v in observed.evidence_views]
    assert proof["original_envelope_radius_m"] == observed.radius
    identity = {k: v for k, v in proof.items() if k not in {"wall_s", "certificate_sha256"}}
    assert hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":"),
                                    allow_nan=False).encode()).hexdigest() \
        == proof["certificate_sha256"]
    controls = np.array(proof["controls_enu_m"])
    position, net = polynomial_family(controls, proof["duration_s"], proof["stop_duration_s"])
    low, high = np.array(proof["center_low_enu_m"]), np.array(proof["center_high_enu_m"])
    assert np.all(low <= net.min(axis=(0, 1)) - 5e-10)
    assert np.all(high >= net.max(axis=(0, 1)) + 5e-10)
    motion = {}
    for order, key in enumerate(("speed_mps", "acceleration_mps2", "jerk_mps3"), 1):
        motion[key] = maximum_norm([p.deriv(order) / proof["duration_s"]**order for p in position])
        assert motion[key] <= limits[key] + 1e-10
    braking = independent_family_bounds(net, proof["stop_duration_s"])
    for key in limits:
        assert braking[key] <= limits[key] + 1e-10
        assert braking[key] <= proof["brake_family_bounds"][key] + 1e-10
    radius = observed.radius
    root_low, root_high = low - radius, high + radius
    assert np.all(root_low >= observed.low) and np.all(root_high <= observed.high)
    depth = proof["spatial_depth"]
    codes = {x["code"] for x in proof["witness"]}
    assert len(codes) == len(proof["witness"])
    volume, covered_low, covered_high = 0, [], []
    levels = {}
    for leaf in proof["witness"]:
        code = leaf["code"]
        assert type(code) is int and code >= 1
        digits, parent = [], code
        while parent > 1:
            digits.append(parent % 8)
            parent //= 8
            assert parent not in codes  # Prefix-free cells cannot overlap.
        assert parent == 1 and len(digits) <= depth
        volume += 8 ** (depth - len(digits))
        a, b = root_low.copy(), root_high.copy()
        for digit in reversed(digits):
            half = (b - a) / 2
            a = a + np.array([(digit >> 2) & 1, (digit >> 1) & 1, digit & 1]) * half
            b = a + half
        if leaf["kind"] == "outside":
            gap = np.maximum(np.maximum(low - b, a - high), 0)
            assert np.linalg.norm(gap) > radius
        else:
            assert leaf["kind"] == "covered"
            covered_low.append(a)
            covered_high.append(b)
            levels.setdefault(len(digits), []).append((a, b))
    assert volume == 8**depth  # Exact integer completeness, no sampled gap test.
    assert len(covered_low) == proof["covered_cells"]
    digest = hashlib.sha256()
    for level in sorted(levels):
        digest.update(np.array([x[0] for x in levels[level]]).tobytes())
        digest.update(np.array([x[1] for x in levels[level]]).tobytes())
    assert digest.hexdigest() == proof["leaf_bounds_sha256"]
    for begin in range(0, len(covered_low), 512):
        assert np.all(observed._covered(np.array(covered_low[begin:begin + 512]),
                                       np.array(covered_high[begin:begin + 512])))
    return {"status": "PASS", "independent_motion_extrema": motion,
            "independent_brake_family_bounds": braking,
            "exact_prefix_free_partition": True, "verified_covered_leaves": len(covered_low)}
