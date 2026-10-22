"""Finite-FOV depth calibration and sensor-only immutable packet; no world pose."""

from dataclasses import dataclass

import numpy as np


def view_rotation(index, scan_roll_rad=0.0):
    forward = np.array(
        ((1, 0, 0), (0, 1, 0), (-1, 0, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))[index], dtype=float
    )
    hint = np.array((0.0, 0.0, 1.0)) if index < 4 else np.array((-1.0, 0.0, 0.0))
    left = np.cross(hint, forward)
    base = np.column_stack((forward, left, np.cross(forward, left)))
    if scan_roll_rad == 0:
        return base
    c, s = np.cos(scan_roll_rad), np.sin(scan_roll_rad)
    return base @ np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def calibration(settings):
    tx, ty = np.tan(np.deg2rad([settings["horizontal_fov_deg"], settings["vertical_fov_deg"]]) / 2)
    u = np.linspace(-tx, tx, settings["width"] + 1)
    v = np.linspace(-ty, ty, settings["height"] + 1)
    ul, vl = np.meshgrid(u[:-1], v[:-1])
    uh, vh = np.meshgrid(u[1:], v[1:])
    rays = np.column_stack((np.ones(ul.size), ((ul + uh) / 2).ravel(), ((vl + vh) / 2).ravel()))
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    return ul.ravel(), uh.ravel(), vl.ravel(), vh.ravel(), rays


@dataclass(frozen=True)
class DepthFrame:
    timestamp_s: float
    sample_index: int
    sequence: int
    view_index: int
    ranges_m: np.ndarray
    free_radius_m: np.ndarray
    hit_mask: np.ndarray
    source: str = "SIMULATED_FINITE_FOV_DEPTH"
    scan_roll_rad: float = 0.0

    def __post_init__(self):
        if not np.isfinite(self.timestamp_s) or self.timestamp_s < 0 or self.sample_index < 0:
            raise ValueError("Depth time/index is invalid")
        if self.view_index not in range(6) or self.sequence < 0:
            raise ValueError("Depth view/sequence is invalid")
        if not np.isfinite(self.scan_roll_rad) or abs(self.scan_roll_rad) > np.pi:
            raise ValueError("Invalid calibrated scan orientation")
        for name, dtype in (("ranges_m", float), ("free_radius_m", float), ("hit_mask", bool)):
            data = np.asarray(getattr(self, name), dtype=dtype)
            if data.ndim != 1 or not data.size or not np.all(np.isfinite(data)):
                raise ValueError("Depth array is invalid")
            object.__setattr__(self, name, np.frombuffer(data.tobytes(), dtype=dtype))
        if (
            self.ranges_m.shape != self.free_radius_m.shape
            or self.hit_mask.shape != self.ranges_m.shape
        ):
            raise ValueError("Depth dimensions differ")
        if np.any(self.free_radius_m < 0) or np.any(self.free_radius_m > self.ranges_m + 1e-9):
            raise ValueError("Conservative beam radius exceeds measured center-ray distance")

    def document(self):
        return {
            key: value.tolist() if isinstance(value, np.ndarray) else value
            for key, value in vars(self).items()
            if key != "scan_roll_rad" or value != 0
        }
