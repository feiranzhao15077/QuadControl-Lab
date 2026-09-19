"""The rate (inner) loop - implemented in Phase 3B-3b-1.

Implements the mathematics frozen by ``docs/control/rate_controller_design.md``
(Phase 3B-1, rulings D-038/D-039/D-040) under the constraints of
``docs/control/phase3b3a_decisions.md`` (D-048…D-051).

The loop is a three-axis PID expressed in the **reference-angular-acceleration**
form (formula RC-U4'):

    e_w    = omega_ref - omega                                    (RC-E1)
    u_cmd  = Kp*e_w + Ki*xi - Kd*omega_dot_meas                    (RC-U4')
    u      = u_cmd + alpha_ref                                     (RC-U6)
    tau    = I @ u + omega x (I @ omega)                           (RC-U7)

so the output is a **physical** body torque in N*m, never a normalised or
actuator-level quantity (F3 / D-022).

INJECTION ONLY (D-038). The controller never reads a file and never imports the
parameter loader: it receives a :class:`~core.params.schema.RateControlParams`
value object, the 3x3 inertia tensor, and ``dt_control_s`` at construction time.
"""

from __future__ import annotations

from controllers.rate.config import epsilon_alpha
from controllers.rate.controller import (
    RATE_AXES,
    FeedforwardFlag,
    RateController,
    RateControlStatus,
    SaturationFlag,
)
from controllers.reference import AllocationFeedback, AttitudeCommand

__all__ = [
    "RATE_AXES",
    "AllocationFeedback",
    "AttitudeCommand",
    "FeedforwardFlag",
    "RateControlStatus",
    "RateController",
    "SaturationFlag",
    "epsilon_alpha",
]
