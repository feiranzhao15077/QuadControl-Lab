"""Control allocation for the frozen X configuration.

Frozen model (Phase 1) / implementation (Phase 2):

* :mod:`core.mixer.geometry` - rotor positions derived from layout and arm length
  (X-3, X-4; ruling N-10 / D-025)
* :func:`~core.mixer.allocation.mixing_matrix` - the frozen allocation matrix
  ``w = A n``, linear in ``n = omega^2`` (X-6, X-7)
* :func:`~core.mixer.allocation.allocate` - the inverse with the SA-3 feasibility
  policy (X-12..X-24; rulings AS-3, AS-4, D-021, D-024)

Interface ruling D-022: the allocator emits **``n = omega^2``**, never ``omega``.

Failure ruling AS-4 / D-024: :func:`~core.mixer.allocation.allocate` returns either
an ``AllocationResult`` or an ``AllocationFailure``. It never clips, never silently
modifies the request, and never returns a bare command vector - so a caller that only
handles the success path fails loudly rather than flying a fictitious vehicle.

Scope boundary: this package does **not** model motor dynamics (that is
:mod:`core.motor`) and contains **no control law** - no PID, no attitude or position
loop.
"""

from __future__ import annotations

from core.mixer.allocation import (
    AllocationFailure,
    AllocationFailureReason,
    AllocationResult,
    Wrench,
    allocate,
    inverse_mixing_matrix,
    is_wrench_realisable,
    mixing_matrix,
    wrench_from_rotor_speed_squared,
)
from core.mixer.geometry import (
    arm_projection_m,
    rotor_azimuths_rad,
    rotor_positions_body_m,
    rotor_x_body_m,
    rotor_y_body_m,
)

__all__ = [
    "AllocationFailure",
    "AllocationFailureReason",
    "AllocationResult",
    "Wrench",
    "allocate",
    "arm_projection_m",
    "inverse_mixing_matrix",
    "is_wrench_realisable",
    "mixing_matrix",
    "rotor_azimuths_rad",
    "rotor_positions_body_m",
    "rotor_x_body_m",
    "rotor_y_body_m",
    "wrench_from_rotor_speed_squared",
]
