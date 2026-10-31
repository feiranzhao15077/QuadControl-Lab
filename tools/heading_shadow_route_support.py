"""Preplanned turning waypoint references, not replacement vehicle states."""

import numpy as np

from navigation.known_map import KnownMapMission
from navigation.reference import ReferencePlan


class RoutePlan(ReferencePlan):
    def __init__(self, start, design):
        self.segments, self.arrivals = [], []
        self.position = np.asarray(start, dtype=float).copy()
        self.time, self.protocol = 0.0, {}
        self.route_points = [self.position.tolist()]
        self.add(self.position, design["hold_s"], "HOVER")
        for offset in design["waypoint_offsets_m"]:
            point = np.asarray(start) + np.asarray(offset)
            self.route_points.append(point.tolist())
            self.add(point, design["segment_duration_s"], "NAVIGATE")
        self.add(self.position, design["hold_s"], "HOVER")
        self.arrivals = [(self.time, self.position.copy())]


class RouteMission(KnownMapMission):
    def reference(self, initial_position, base):
        return RoutePlan(initial_position, self.planning["calibration"])
