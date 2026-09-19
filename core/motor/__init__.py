"""Motor and propeller model.

Frozen model (Phase 1) / implementation (Phase 2):

* :func:`rotor_forces` - thrust ``T_i = k_T n_i``, drag torque ``Q_i = k_Q n_i``
  and the signed reaction ``-s_i Q_i`` about ``+z_b`` (M-2, M-3, M-4, M-5, M-6)
* :func:`saturate_rotor_speed_squared` - the explicit speed window (M-10)
* :func:`hover_rotor_speed_radps`, :func:`hover_command` - the hover solution
  (M-15, D-22)
* :func:`max_collective_thrust_N`, :func:`thrust_to_weight_ratio`,
  :func:`torque_to_thrust_ratio_m` - derived quantities (M-7, M-9, M-12)

Interface ruling D-022: the allocator emits ``n = omega^2``, so this module accepts
``n``. Quasi-static operation is FROZEN (AS-1 / D-018), so there is no rotor-speed
state and no ``omega_dot`` equation here.

Scope boundary: this package does **not** allocate (that is :mod:`core.mixer`), and
contains **no control law**.
"""

from __future__ import annotations

from core.motor.errors import MotorModelError
from core.motor.propeller import (
    MAX_THRUST_TOLERANCE,
    RotorForces,
    SaturationResult,
    collective_thrust_N,
    hover_command,
    hover_rotor_speed_radps,
    hover_rotor_speed_squared_radps2,
    max_collective_thrust_N,
    rotor_drag_torque_Nm,
    rotor_forces,
    rotor_speed_from_command,
    rotor_speed_squared_from_command,
    rotor_spin_signs,
    rotor_thrust_N,
    saturate_rotor_speed_squared,
    thrust_to_weight_ratio,
    torque_to_thrust_ratio_m,
    yaw_torque_from_drag_Nm,
)

__all__ = [
    "MAX_THRUST_TOLERANCE",
    "MotorModelError",
    "RotorForces",
    "SaturationResult",
    "collective_thrust_N",
    "hover_command",
    "hover_rotor_speed_radps",
    "hover_rotor_speed_squared_radps2",
    "max_collective_thrust_N",
    "rotor_drag_torque_Nm",
    "rotor_forces",
    "rotor_speed_from_command",
    "rotor_speed_squared_from_command",
    "rotor_spin_signs",
    "rotor_thrust_N",
    "saturate_rotor_speed_squared",
    "thrust_to_weight_ratio",
    "torque_to_thrust_ratio_m",
    "yaw_torque_from_drag_Nm",
]
