"""The outer (position/altitude) loop - implemented in Phase 4-5.

Holds **both** outer-loop entry points, as ruling **CF-7** requires: altitude belongs
here, and there is deliberately no ``controllers/altitude`` package.

* :class:`~controllers.position.altitude.AltitudeController` - altitude only; the
  horizontal demand is identically zero.
* :class:`~controllers.position.controller.PositionController` - the full 3D loop, which
  adds the horizontal channels to the same shared vertical channel and composition layer.

They are **mutually exclusive**: running both would let two controllers decide
``total_thrust_N`` in the same cycle, and the thrust channel has exactly one owner
(``P4-T-1``).

The mathematics is frozen by:

* ``docs/control/phase4_outer_loop_design.md`` (D-057) - errors, gains, force vector,
  tilt bound, Gram-Schmidt attitude reference, parallel degeneracy;
* ``docs/control/phase4_outer_controller_design.md`` (D-058) - state, ordering,
  conditional integration, zero-thrust rule, the consistency proof;
* ``docs/control/phase4_parameter_assembly_design.md`` (D-059) - units and classification.

Design properties that are easy to get wrong and are therefore stated here:

* **``xi(k)`` is used, ``xi(k+1)`` is stored** - the same ordering discipline as CL-6 in
  the rate loop. Reversing it introduces a one-step lead.
* **No ``AllocationFeedback``**: anti-windup is conditional integration judged from this
  loop's own saturation flags, never from the allocator's report.
* **No Euler angles** as an internal representation; the attitude reference is built by
  orthogonalisation from the thrust direction and the heading.
* **Injection only**: no file access, no ``ParamLoader``, no ``core.dynamics``,
  ``core.motor`` or ``core.mixer`` (rules A2/A4/A7).
"""

from __future__ import annotations

from controllers.position.altitude import AltitudeController
from controllers.position.channels import (
    CompositionConfig,
    VerticalChannel,
    VerticalChannelConfig,
    VerticalStep,
    compose_force_vector,
    horizontal_limit_from_tilt,
)
from controllers.position.controller import HorizontalChannelConfig, PositionController
from controllers.position.orientation import (
    build_reference_rotation,
    quaternion_from_matrix,
    reference_attitude_quaternion,
    thrust_direction_from_force,
)

__all__ = [
    "AltitudeController",
    "CompositionConfig",
    "HorizontalChannelConfig",
    "PositionController",
    "VerticalChannel",
    "VerticalChannelConfig",
    "VerticalStep",
    "build_reference_rotation",
    "compose_force_vector",
    "horizontal_limit_from_tilt",
    "quaternion_from_matrix",
    "reference_attitude_quaternion",
    "thrust_direction_from_force",
]
