"""Sensor-derived occupancy and conservative free-space certificates. No truth owner."""

from dataclasses import dataclass

import numpy as np

from core.contracts.depth_measurement import calibration, view_rotation
from navigation.free_volume import balls_in_view
from navigation.world import Box, intersects, segment_box_distance

OCTANTS = np.array([(x, y, z) for x in (0, 1) for y in (0, 1) for z in (0, 1)])


@dataclass
class LocatedView:
    packet: object
    origin: np.ndarray
    rotation: np.ndarray
    source: str


class ObservedMap:
    def __init__(self, protocol):
        self.settings = protocol["sensor"]
        self.low = tuple(protocol["world_min_enu_m"])
        self.high = tuple(protocol["world_max_enu_m"])
        self.height = protocol["navigation"]["cruise_height_m"]
        self.grid = protocol["mapping"]["voxel_m"]
        self.body_radius = protocol["body_envelope_radius_m"]
        self.ul, self.uh, self.vl, self.vh, self.rays = calibration(self.settings)
        self.margin = self.settings["position_budget_m"] + 2 * self.settings["range_m"] * np.sin(
            np.deg2rad(self.settings["attitude_budget_deg"]) / 2
        )
        self.inflation = (
            sum(
                protocol[key]
                for key in (
                    "body_envelope_radius_m",
                    "minimum_surface_clearance_m",
                    "tracking_budget_m",
                    "braking_reserve_m",
                )
            )
            + self.margin
        )
        self.radius = self.inflation - self.margin
        self.cells = set()
        self.views = {}
        self.revision = 0
        self.spheres = []
        self.boxes = ()
        self._columns = set()
        # V2 is opt-in; frozen Phase 5/6/7 protocols retain their original method.
        self.volume_v2 = (
            protocol["navigation"].get("certificate_model") == "EUCLIDEAN_BEAM_UNION_V2"
        )
        self.certified_capsules = []
        self.scan_views = {}
        self.bootstrap_model = protocol["navigation"].get("bootstrap_model")
        if self.bootstrap_model not in {None, "POSE_BOUNDED_SIX_CONE_V1"}:
            raise ValueError("Unknown bootstrap certificate model")
        if self.bootstrap_model and not self.volume_v2:
            raise ValueError("Pose-bounded bootstrap requires the V2 volume model")
        if self.bootstrap_model and any(
            not np.isfinite(self.settings[k]) or self.settings[k] < 0
            for k in ("position_budget_m", "attitude_budget_deg")
        ):
            raise ValueError("Bootstrap pose budgets must be finite and nonnegative")
        self.bootstrap_proof = None
        self.initial_prior_center = None

    @property
    def evidence_views(self):
        return self.scan_views.values() if self.volume_v2 else self.views.values()

    def update(self, packet, state, source):
        origin = state.position_world_m.copy()
        if (
            self.bootstrap_model
            and self.initial_prior_center is None
            and packet.sequence == 0
            and packet.timestamp_s == 0.0
        ):
            self.initial_prior_center = origin.copy()
        rotation = state.rotation_wb @ view_rotation(packet.view_index, packet.scan_roll_rad)
        self.views[packet.view_index] = LocatedView(packet, origin, rotation, source)
        if self.volume_v2:
            self.scan_views[(packet.view_index, packet.scan_roll_rad)] = self.views[
                packet.view_index
            ]
        points = (
            origin
            + (self.rays[packet.hit_mask] * packet.ranges_m[packet.hit_mask, None]) @ rotation.T
        )
        if self.volume_v2:
            for start, end in self.certified_capsules:
                delta = end - start
                squared = float(delta @ delta)
                t = (
                    np.clip((points - start) @ delta / squared, 0, 1)
                    if squared
                    else np.zeros(len(points))
                )
                distance = np.linalg.norm(points - start - t[:, None] * delta, axis=1)
                # A measured hit deeper inside than the pose budget contradicts
                # static historical free space. Fail closed before accepting it.
                if np.any(distance < self.radius - self.margin - 1e-6):
                    raise ValueError("STATIC_CERTIFICATE_CONTRADICTION")
        cells = {tuple(map(int, np.floor(point / self.grid))) for point in points}
        new = cells - self.cells
        self.cells.update(new)
        if new:
            self.revision += 1
            relevant = {
                cell[:2]
                for cell in self.cells
                if abs((cell[2] + 0.5) * self.grid - self.height) <= self.inflation + self.grid
            }
            if relevant != self._columns:
                self._columns = relevant
                self.boxes = tuple(
                    Box(
                        f"observed:{x}:{y}",
                        (x * self.grid, y * self.grid, 0.0),
                        ((x + 1) * self.grid, (y + 1) * self.grid, self.high[2]),
                    )
                    for x, y in sorted(relevant)
                )
        return sorted(new)

    def flight_inside(self, point):
        return abs(point[2] - self.height) < 1e-9 and all(
            self.low[a] + self.inflation <= point[a] <= self.high[a] - self.inflation
            for a in (0, 1)
        )

    def line_free(self, start, end):
        return (
            self.flight_inside(start)
            and self.flight_inside(end)
            and not any(intersects(start, end, box, self.inflation) for box in self.boxes)
        )

    def bootstrap(self, settings):
        if self.bootstrap_model:
            return self._pose_bounded_bootstrap(settings)
        if len(self.views) != 6:
            return False
        if self.volume_v2 and len(self.scan_views) < 6 * len(
            self.settings.get("scan_roll_pattern_deg", [0.0])
        ):
            return False
        first = self.views[0]
        evidence = tuple(self.evidence_views)
        origins = np.array([view.origin for view in evidence])
        spread = float(np.max(np.linalg.norm(origins - first.origin, axis=1)))
        attitudes = [
            view.rotation @ view_rotation(view.packet.view_index, view.packet.scan_roll_rad).T
            for view in evidence
        ]
        reference = first.rotation @ view_rotation(0, first.packet.scan_roll_rad).T
        angular = max(
            np.arccos(np.clip((np.trace(reference.T @ r) - 1) / 2, -1, 1)) for r in attitudes
        )
        if (
            spread > settings["bootstrap_origin_spread_m"]
            or np.rad2deg(angular) > settings["bootstrap_attitude_spread_deg"]
        ):
            return False
        # Each 120-degree cube-face view contains its 90-degree face cone with
        # >=12.2 degrees spherical angular margin. Translation/attitude budgets
        # consume <12.2 degrees outside the valid initial vehicle envelope.
        inner = self.body_radius - self.settings["position_budget_m"]
        angle = (
            np.arcsin((spread + self.settings["position_budget_m"]) / inner)
            + angular
            + np.deg2rad(self.settings["attitude_budget_deg"])
        )
        if angle >= np.deg2rad(12.0):
            return False
        radius = min(
            settings["bootstrap_radius_cap_m"],
            min(float(np.min(v.packet.free_radius_m)) for v in evidence) - self.margin - spread,
        )
        if radius < self.radius:
            return False
        self.spheres.append((first.origin.copy(), radius))
        return True

    def _pose_bounded_bootstrap(self, settings):
        """Certify a sphere from six zero-roll cones and a valid body-sphere prior.

        A 90-degree cube-face cone has a known angular inset in a wider camera
        cone. Translation, inter-view body rotation and BOTH localization error
        budgets must fit inside that inset. The inner ball uses only the existing
        collision-free enclosing-vehicle prior, eroded by position uncertainty
        and displacement from the FIRST accepted origin, never reset in motion.
        No measured pose-spread threshold is used as a proxy for this proof.
        """
        evidence = tuple(self.evidence_views)
        proof = {
            "model": self.bootstrap_model,
            "accepted": False,
            "frame_sequences": [v.packet.sequence for v in evidence],
            "reason": "INCOMPLETE_SCAN",
        }
        self.bootstrap_proof = proof
        count = 6 * len(self.settings.get("scan_roll_pattern_deg", [0.0]))
        zero = {v.packet.view_index: v for v in evidence if v.packet.scan_roll_rad == 0.0}
        if (
            len(self.views) != 6
            or len(self.scan_views) < count
            or len(zero) != 6
            or self.initial_prior_center is None
        ):
            return False
        first = self.views[0]
        reference = first.rotation @ view_rotation(0, first.packet.scan_roll_rad).T
        chosen = [zero[i] for i in range(6)]
        spread = float(max(np.linalg.norm(v.origin - first.origin) for v in chosen))
        angular = max(
            np.arccos(
                np.clip((np.trace(reference.T @ (v.rotation @ view_rotation(i).T)) - 1) / 2, -1, 1)
            )
            for i, v in enumerate(chosen)
        )
        shift = float(np.linalg.norm(first.origin - self.initial_prior_center))
        inner = self.body_radius - self.settings["position_budget_m"] - shift
        tangent = min(-self.ul.min(), self.uh.max(), -self.vl.min(), self.vh.max())
        # Distance on S2 from (1,1,1)/sqrt(3) to a camera side plane.
        inset = np.arcsin((tangent - 1) / np.sqrt(3 * (1 + tangent**2)))
        allowed = min(np.deg2rad(12.0), inset)  # Retain the former geometric 12° bound.
        offset = spread + self.settings["position_budget_m"]
        proof.update(
            zero_roll_sequences=[v.packet.sequence for v in chosen],
            center_enu_m=first.origin.tolist(),
            origin_spread_m=spread,
            attitude_spread_deg=float(np.rad2deg(angular)),
            inner_prior_radius_m=inner,
            initial_prior_center_enu_m=self.initial_prior_center.tolist(),
            prior_center_shift_m=shift,
            position_budget_m=self.settings["position_budget_m"],
            attitude_budget_deg=self.settings["attitude_budget_deg"],
            angular_inset_deg=float(np.rad2deg(inset)),
            angular_limit_deg=float(np.rad2deg(allowed)),
            reason="UNCERTAINTY_OUTSIDE_CONE_INSET",
        )
        if not (
            np.isfinite(spread) and np.isfinite(angular) and inner > offset >= 0 and allowed > 0
        ):
            return False
        required = (
            np.arcsin(offset / inner) + angular + np.deg2rad(self.settings["attitude_budget_deg"])
        )
        proof["required_angle_deg"] = float(np.rad2deg(required))
        if required >= allowed - 1e-10:
            return False
        radius = min(
            settings["bootstrap_radius_cap_m"],
            min(float(np.min(v.packet.free_radius_m)) for v in evidence) - self.margin - spread,
        )
        proof.update(radius_m=radius, reason="INSUFFICIENT_RADIAL_FREE_SPACE")
        if not np.isfinite(radius) or radius < self.radius:
            return False
        self.spheres.append((first.origin.copy(), radius))
        proof.update(accepted=True, reason="POSE_BOUNDED_CONE_COVERAGE")
        return True

    def _covered(self, low, high):
        corners = low[:, None, :] + OCTANTS[None, :, :] * (high - low)[:, None, :]
        covered = np.zeros(len(low), dtype=bool)
        for center, radius in self.spheres:
            covered |= np.max(np.linalg.norm(corners - center, axis=2), axis=1) <= radius - 1e-10
        if self.volume_v2:
            for start, end in self.certified_capsules:
                delta = end - start
                squared = float(delta @ delta)
                t = (
                    np.clip((corners - start) @ delta / squared, 0, 1)
                    if squared
                    else np.zeros(corners.shape[:2])
                )
                distance = np.linalg.norm(corners - start - t[:, :, None] * delta, axis=2)
                covered |= np.max(distance, axis=1) < self.radius - 1e-10
        # Pose uncertainty pads the full query box before projection. The per-bin
        # radial lower bounds cover ALL rays in the angular bin, not center rays only.
        padded = (
            low[:, None, :]
            - self.margin
            + OCTANTS[None, :, :] * (high - low + 2 * self.margin)[:, None, :]
        )
        for view in self.evidence_views:
            indices = np.flatnonzero(~covered)
            if not len(indices):
                break
            camera = (padded[indices] - view.origin) @ view.rotation
            forward = camera[:, :, 0]
            uv = camera[:, :, 1:] / np.maximum(forward[:, :, None], 1e-12)
            lower, upper = uv.min(axis=1), uv.max(axis=1)
            inside = (
                (forward.min(axis=1) > 0)
                & (lower[:, 0] >= self.ul.min())
                & (upper[:, 0] <= self.uh.max())
                & (lower[:, 1] >= self.vl.min())
                & (upper[:, 1] <= self.vh.max())
            )
            touched = (
                (self.uh[None, :] >= lower[:, 0, None])
                & (self.ul[None, :] <= upper[:, 0, None])
                & (self.vh[None, :] >= lower[:, 1, None])
                & (self.vl[None, :] <= upper[:, 1, None])
            )
            limit = np.min(np.where(touched, view.packet.free_radius_m[None, :], np.inf), axis=1)
            farthest = np.max(np.linalg.norm(camera, axis=2), axis=1)
            covered[indices] |= inside & (farthest < limit - 1e-9)
        if self.volume_v2:
            # A ball enclosing a leaf, expanded by the unchanged Euclidean pose
            # budget, avoids coupling the farthest corner with an unrelated
            # pixel's shortest radial bound. Every unsafe pixel tail is checked.
            center = (low + high) / 2
            radii = np.linalg.norm(high - low, axis=1) / 2 + self.margin
            for view in self.evidence_views:
                indices = np.flatnonzero(~covered)
                if not len(indices):
                    break
                camera = (center[indices] - view.origin) @ view.rotation
                covered[indices] |= balls_in_view(
                    camera,
                    radii[indices],
                    view.packet.free_radius_m,
                    self.ul,
                    self.uh,
                    self.vl,
                    self.vh,
                )
        return covered

    def certify(self, start, end, depth):
        start, end = np.array(start), np.array(end)
        if self.volume_v2:
            for a, b in self.certified_capsules:
                delta = b - a
                squared = float(delta @ delta)
                points = np.array([start, end])
                if squared > 0:
                    t = np.clip((points - a) @ delta / squared, 0, 1)
                    distance = np.linalg.norm(points - a - t[:, None] * delta, axis=1)
                else:
                    distance = np.linalg.norm(points - a, axis=1)
                # Equal-radius capsules: a center segment lying exactly within
                # the old center segment is a subset of the old certificate.
                # Exact zero prevents expanding the proof by a numerical epsilon.
                if np.all(distance == 0):
                    return True, 0
            # A necessary (never sufficient) test avoids expanding an octree in
            # obviously unknown space. Only full-volume coverage can admit it.
            probes = np.array([start, (start + end) / 2, end])
            if not np.all(self._covered(probes, probes)):
                return False, len(probes)

        def admitted(checked):
            if self.volume_v2:
                # Static-world evidence only. Never cache an unsuccessful query.
                self.certified_capsules.append((start.copy(), end.copy()))
            return True, checked

        low = np.array([np.minimum(start, end) - self.radius])
        high = np.array([np.maximum(start, end) + self.radius])
        checked = 0
        for level in range(depth + 1):
            # Exclude cells wholly outside the requested swept sphere; all other
            # cells must be wholly covered or subdivided. No point sampling proof.
            relevant = []
            for i, (a, b) in enumerate(zip(low, high, strict=True)):
                if (
                    segment_box_distance(start, end, Box("query", tuple(a), tuple(b)))
                    <= self.radius
                ):
                    relevant.append(i)
            low, high = low[relevant], high[relevant]
            if not len(low):
                return admitted(checked)
            checked += len(low)
            pending = ~self._covered(low, high)
            low, high = low[pending], high[pending]
            if not len(low):
                return admitted(checked)
            if level == depth:
                return False, checked
            half = (high - low) / 2
            childlow = low[:, None, :] + OCTANTS[None, :, :] * half[:, None, :]
            low = childlow.reshape(-1, 3)
            high = (childlow + half[:, None, :]).reshape(-1, 3)
        return False, checked
