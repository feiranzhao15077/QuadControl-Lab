"""The attitude (outer) loop - implemented in Phase 3B-3b-2.

Implements the mathematics frozen by ``docs/control/attitude_controller_design.md``
(D-036 no integral, D-041 output contract) and the parameter set frozen by
``docs/control/phase3b3a_decisions.md``.

See :mod:`controllers.attitude.controller` for the module-level reasoning. The
short version:

* **no integral and no integral state**, hence no anti-windup and no
  ``AllocationFeedback`` input (D-036 / AT-36);
* **no derivative term** - damping belongs to the rate loop (AT-21);
* **injection only** - no file access, no ``ParamLoader``, no ``core.dynamics``
  (D-038);
* the derived tilt bound ``2 sin(max_tilt_rad / 2)`` is computed at construction and
  never stored as configuration (AT-C4a).
"""

from __future__ import annotations

from controllers.attitude.controller import (
    ATTITUDE_AXES,
    AttitudeController,
    AttitudeControlStatus,
    AttitudeSaturationFlag,
    attitude_error_body_rad,
    quaternion_conjugate,
    quaternion_multiply,
    shortest_path_quaternion,
)
from controllers.reference import AttitudeCommand, AttitudeReference

__all__ = [
    "ATTITUDE_AXES",
    "AttitudeCommand",
    "AttitudeControlStatus",
    "AttitudeController",
    "AttitudeReference",
    "AttitudeSaturationFlag",
    "attitude_error_body_rad",
    "quaternion_conjugate",
    "quaternion_multiply",
    "shortest_path_quaternion",
]
