"""Rotor geometry derived from the frozen X configuration.

Implements formulas X-3 and X-4 of ``docs/theory/mixer_model.md``:

    r_i = [ x_i , y_i , z_off ] ,   a = L / sqrt(2) ,   ||r_i|| = L

with the frozen numbering (ruling CF-2):

===========  =============  =========  =========  ======
rotor ``i``  corner         ``x_i``    ``y_i``    spin
===========  =============  =========  =========  ======
0            front-right    ``+a``     ``-a``     -1
1            front-left     ``+a``     ``+a``     +1
2            rear-left      ``-a``     ``+a``     -1
3            rear-right     ``-a``     ``-a``     +1
===========  =============  =========  =========  ======

Sign conventions: ``x_b`` is forward and ``y_b`` is **left** (Body FLU), so a rotor
"left" of the centre line has ``y_i > 0``. ``L`` is the distance from the rotor axis
to the body-frame origin, i.e. ``||r_i|| = L`` - not the diagonal motor spacing and
not the same-side spacing (``mixer_model.md`` §2.1 warns about that confusion).

Rotor positions are **derived**, never stored (ruling N-10 / D-025): with the layout
frozen, storing them too would create a second source of truth.
"""

from __future__ import annotations

import numpy as np

from core.params import QuadParams

__all__ = [
    "arm_projection_m",
    "rotor_azimuths_rad",
    "rotor_positions_body_m",
    "rotor_x_body_m",
    "rotor_y_body_m",
]

#: Unit in-plane corner directions for the frozen X layout, indexed by rotor id.
_X_LAYOUT_CORNERS = np.array(
    [
        [+1.0, -1.0],  # 0 front-right
        [+1.0, +1.0],  # 1 front-left
        [-1.0, +1.0],  # 2 rear-left
        [-1.0, -1.0],  # 3 rear-right
    ]
)


def arm_projection_m(params: QuadParams) -> float:
    """``a = L / sqrt(2)``: the in-plane projection of each rotor position (X-3), m."""
    return params.frame.arm_length_m / np.sqrt(2.0)


def rotor_positions_body_m(params: QuadParams) -> np.ndarray:
    """``r_i`` for every rotor, Body FLU, metres (formula X-4).

    Shape ``(rotor_count, 3)``. The ``z`` component is the rotor-plane offset
    (``frame.rotor_plane_offset_body_m``); it does **not** affect the moment arms
    (formula D-15 shows the cross product cancels it), which is why the allocation
    matrix below only uses ``x_i`` and ``y_i``.
    """
    projection = arm_projection_m(params)
    in_plane = _X_LAYOUT_CORNERS[: params.frame.rotor_count] * projection
    plane_offset = params.frame.rotor_plane_offset_body_m
    return np.column_stack(
        (in_plane[:, 0], in_plane[:, 1], np.full(params.frame.rotor_count, plane_offset))
    )


def rotor_x_body_m(params: QuadParams) -> np.ndarray:
    """``x_i`` per rotor, Body FLU, metres (forward component)."""
    return rotor_positions_body_m(params)[:, 0]


def rotor_y_body_m(params: QuadParams) -> np.ndarray:
    """``y_i`` per rotor, Body FLU, metres (left component)."""
    return rotor_positions_body_m(params)[:, 1]


def rotor_azimuths_rad(params: QuadParams) -> np.ndarray:
    """In-plane azimuth ``atan2(y_i, x_i)`` per rotor, radians.

    For the X layout this is ``(-45, +45, +135, -135)`` degrees in the ``x_b -> y_b``
    sense, i.e. the rotors are numbered counter-clockwise seen from above
    (``mixer_model.md`` §2.1).
    """
    positions = rotor_positions_body_m(params)
    return np.arctan2(positions[:, 1], positions[:, 0])
