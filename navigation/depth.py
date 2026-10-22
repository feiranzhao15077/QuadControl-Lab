"""Privileged ideal depth generation only. Navigator never receives this object."""

import numpy as np

from core.contracts.depth_measurement import DepthFrame, calibration, view_rotation
from core.state import QuadState
from navigation.beam_volume import clipped_minimum_radius
from simulation.scheduler import CommittedState

OCTANTS = np.array([(x, y, z) for x in (0, 1) for y in (0, 1) for z in (0, 1)])
EDGES = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.sum(OCTANTS[a] != OCTANTS[b]) == 1]


class FiniteFovDepthSensor:
    def __init__(self, world, settings):
        self._world, self.settings = world, settings
        self.ul, self.uh, self.vl, self.vh, self.rays = calibration(settings)
        self.count = 0

    def sample(self, step, committed):
        if not isinstance(committed, CommittedState) or committed.step_index != step.step_index:
            raise RuntimeError("Depth requires the current scheduler committed state")
        state = QuadState.from_vector(committed.vector)
        origin = state.position_world_m
        view = self.count % 6
        pattern = self.settings.get("scan_roll_pattern_deg", [0.0])
        scan_roll = float(np.deg2rad(pattern[(self.count // 6) % len(pattern)]))
        rotation = state.rotation_wb @ view_rotation(view, scan_roll)
        directions = self.rays @ rotation.T
        maximum = self.settings["range_m"]
        distance = np.full(len(self.rays), maximum)
        first_ids = np.full(len(self.rays), "NONE", dtype=object)
        free = distance.copy()
        world = self._world
        # Conservative directional bounds on world-boundary plane ranges.
        minimum_denominator = np.sqrt(
            1
            + np.minimum(self.ul**2, self.uh**2) * (self.ul * self.uh > 0)
            + np.minimum(self.vl**2, self.vh**2) * (self.vl * self.vh > 0)
        )
        for axis in range(3):
            for sign, bound in ((-1, world.low[axis]), (1, world.high[axis])):
                numerator = sign * rotation[axis]
                cosine_upper = np.minimum(
                    1.0,
                    (
                        numerator[0]
                        + numerator[1] * np.where(numerator[1] >= 0, self.uh, self.ul)
                        + numerator[2] * np.where(numerator[2] >= 0, self.vh, self.vl)
                    )
                    / minimum_denominator,
                )
                offset = max(0.0, sign * (bound - origin[axis]))
                free = np.minimum(
                    free,
                    np.divide(
                        offset,
                        cosine_upper,
                        out=np.full_like(free, np.inf),
                        where=cosine_upper > 1e-12,
                    ),
                )
                radial = sign * directions[:, axis]
                hit_distance = np.divide(
                    offset, radial, out=np.full_like(distance, np.inf), where=radial > 1e-12
                )
                first_ids[hit_distance < distance] = "WORLD_BOUNDARY"
                distance = np.minimum(distance, hit_distance)
        for box in world.boxes:
            low, high = np.array(box.low), np.array(box.high)
            inverse = np.divide(
                1.0,
                directions,
                out=np.full_like(directions, np.inf),
                where=np.abs(directions) > 1e-15,
            )
            t1, t2 = (low - origin) * inverse, (high - origin) * inverse
            near, far = np.max(np.minimum(t1, t2), axis=1), np.min(np.maximum(t1, t2), axis=1)
            hits = (far >= np.maximum(near, 0)) & (far >= 0)
            first_ids[hits & (np.maximum(near, 0) < distance)] = box.id
            distance = np.minimum(distance, np.where(hits, np.maximum(near, 0), np.inf))
            corners = (low + OCTANTS * (high - low) - origin) @ rotation
            if np.max(corners[:, 0]) <= 1e-9:
                continue
            # Clip to the positive camera halfspace before perspective bounding.
            vertices = [p for p in corners if p[0] >= 1e-9]
            for a, b in EDGES:
                if (corners[a, 0] - 1e-9) * (corners[b, 0] - 1e-9) < 0:
                    t = (1e-9 - corners[a, 0]) / (corners[b, 0] - corners[a, 0])
                    vertices.append(corners[a] + t * (corners[b] - corners[a]))
            vertices = np.array(vertices)
            uv = vertices[:, 1:] / vertices[:, 0, None]
            u0, v0 = uv.min(axis=0)
            u1, v1 = uv.max(axis=0)
            touched = (
                (self.uh >= u0 - 1e-10)
                & (self.ul <= u1 + 1e-10)
                & (self.vh >= v0 - 1e-10)
                & (self.vl <= v1 + 1e-10)
            )
            closest = float(np.linalg.norm(np.maximum(np.maximum(low - origin, origin - high), 0)))
            indices = np.flatnonzero(touched & (closest < free))
            if len(indices):
                clipped = clipped_minimum_radius(
                    rotation,
                    origin,
                    low,
                    high,
                    self.ul[indices],
                    self.uh[indices],
                    self.vl[indices],
                    self.vh[indices],
                    self.settings["beam_bound_arithmetic_guard_m"],
                )
                free[indices] = np.minimum(free[indices], clipped)
        packet = DepthFrame(
            step.time_s,
            step.step_index,
            self.count,
            view,
            distance,
            free,
            distance < maximum - 1e-9,
            scan_roll_rad=scan_roll,
        )
        self.latest_audit = {
            "time_s": step.time_s,
            "frame_sequence": self.count,
            "first_hit_ids": first_ids.tolist(),
            "truth_origin_enu_m": origin.tolist(),
        }
        self.count += 1
        return packet
