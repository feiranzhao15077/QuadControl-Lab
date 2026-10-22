"""Deterministic bounded 3D A*, exact edge validation and conservative shortcutting."""

from __future__ import annotations

import heapq
import itertools
import math
import time

import numpy as np


class PlanningRejected(RuntimeError):
    def __init__(self, reason, *, expanded=0):
        super().__init__(reason)
        self.reason, self.expanded = reason, expanded


def plan_path(world, start, goal, settings):
    started = time.monotonic()
    deadline = started + settings["timeout_s"]
    if time.monotonic() >= deadline:
        raise PlanningRejected("TIMEOUT")
    for name, point in (("START", start), ("GOAL", goal)):
        if not world.line_free(point, point):
            raise PlanningRejected(name + "_BLOCKED")
    grid = settings["grid_m"]
    low = np.array(world.low)
    shape = tuple(round((b - a) / grid) + 1 for a, b in zip(world.low, world.high, strict=True))

    def node(point):
        result = tuple(round((point[a] - low[a]) / grid) for a in range(3))
        if not np.allclose(position(result), point, rtol=0, atol=1e-10):
            raise ValueError("Frozen start/goal must be on the declared planning lattice")
        return result

    def position(index):
        return tuple(low[a] + index[a] * grid for a in range(3))

    first, last = node(start), node(goal)
    sequence = itertools.count()
    queue = [(math.dist(start, goal), next(sequence), 0.0, first)]
    costs, parents = {first: 0.0}, {}
    closed = set()
    valid = {}
    while queue:
        if time.monotonic() >= deadline:
            raise PlanningRejected("TIMEOUT", expanded=len(closed))
        _, _, cost, current = heapq.heappop(queue)
        if current in closed:
            continue
        if current == last:
            indices = [current]
            while current in parents:
                current = parents[current]
                indices.append(current)
            raw = [position(index) for index in reversed(indices)]
            # A shortcut is admitted only after a continuous expanded-box check.
            points, index = [raw[0]], 0
            while index < len(raw) - 1:
                if time.monotonic() >= deadline:
                    raise PlanningRejected("TIMEOUT", expanded=len(closed))
                far = len(raw) - 1
                while far > index + 1 and not world.line_free(raw[index], raw[far]):
                    far -= 1
                points.append(raw[far])
                index = far
            length = sum(math.dist(a, b) for a, b in itertools.pairwise(points))
            if length > settings["maximum_path_length_m"]:
                raise PlanningRejected("PATH_TOO_LONG", expanded=len(closed))
            elapsed = time.monotonic() - started
            if elapsed >= settings["timeout_s"]:
                raise PlanningRejected("TIMEOUT", expanded=len(closed))
            return {
                "points_enu_m": points,
                "lattice_path_enu_m": raw,
                "length_m": length,
                "expanded": len(closed),
                "elapsed_wall_s": elapsed,
                "raw_lattice_points": len(raw),
            }
        closed.add(current)
        if len(closed) > settings["maximum_expansions"]:
            raise PlanningRejected("EXPANSION_LIMIT", expanded=len(closed))
        p = position(current)
        for axis in range(3):
            for sign in (-1, 1):
                neighbor = list(current)
                neighbor[axis] += sign
                neighbor = tuple(neighbor)
                if not 0 <= neighbor[axis] < shape[axis] or neighbor in closed:
                    continue
                q = position(neighbor)
                if neighbor not in valid:
                    valid[neighbor] = world.line_free(q, q)
                if not valid[neighbor] or not world.line_free(p, q):
                    continue
                candidate = cost + grid
                if candidate < costs.get(neighbor, math.inf):
                    costs[neighbor], parents[neighbor] = candidate, current
                    heapq.heappush(
                        queue, (candidate + math.dist(q, goal), next(sequence), candidate, neighbor)
                    )
    raise PlanningRejected("NO_PATH", expanded=len(closed))
