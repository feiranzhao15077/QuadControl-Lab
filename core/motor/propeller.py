"""Motor and propeller model - the actuator's forward map.

Implements ``docs/theory/motor_model.md``:

* M-2/M-19  ``T_i = k_T omega_i^2 = k_T n_i``            (thrust)
* M-3       ``Q_i = k_Q omega_i^2 = k_Q n_i``            (drag-torque magnitude)
* M-4       the reaction on the body is ``-s_i Q_i z_b``  (angular momentum)
* M-5/M-6   collective thrust and the drag contribution to yaw torque
* M-7       ``rho_TQ = k_Q / k_T`` has the dimension of a length
* M-9       thrust-to-weight ratio
* M-10      speed saturation (explicit, never implicit)
* M-11/M-12 thrust bounds and maximum collective thrust
* M-15      hover command from the inverse of M-13
* M-16      quasi-static: rotor speed follows the command with no lag (AS-1)

Interface ruling D-022: ``core.mixer`` emits ``n = omega^2``, so this module takes
``n`` and computes ``omega = sqrt(n)`` only where a speed is genuinely needed
(formulas M-18/M-19). Keeping the interface in ``n`` keeps ``w = A n`` linear
(``docs/theory/mixer_model.md`` §6.3.4).

Assumption A-06 / ruling AS-1: there is no rotor-speed state, no first-order lag
and no ``omega_dot`` equation. Formula M-17 exists in the theory document as a
*future extension* (E-02) and is deliberately not implemented.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from core.motor.errors import MotorModelError
from core.params import QuadParams

__all__ = [
    "MAX_THRUST_TOLERANCE",
    "RotorForces",
    "SaturationResult",
    "collective_thrust_N",
    "hover_command",
    "hover_rotor_speed_radps",
    "hover_rotor_speed_squared_radps2",
    "max_collective_thrust_N",
    "rotor_drag_torque_Nm",
    "rotor_forces",
    "rotor_spin_signs",
    "rotor_thrust_N",
    "saturate_rotor_speed_squared",
    "thrust_to_weight_ratio",
    "torque_to_thrust_ratio_m",
    "yaw_torque_from_drag_Nm",
]

#: Relative slack allowed when comparing a thrust against its ceiling.
MAX_THRUST_TOLERANCE = 1e-12


def _as_speed_squared(command: np.ndarray) -> np.ndarray:
    array = np.asarray(command, dtype=float).reshape(-1)
    if array.size == 0:
        raise MotorModelError("rotor command vector is empty")
    if not np.all(np.isfinite(array)):
        raise MotorModelError("rotor command contains a non-finite entry")
    if np.any(array < 0.0):
        worst = float(np.min(array))
        raise MotorModelError(
            f"rotor speed squared cannot be negative (n = omega^2), got min {worst:.6g}. "
            f"The allocator must never emit this: an unrepairable request has to be reported "
            f"as AllocationFailure, not clipped (AS-4 / D-024)."
        )
    return array


def rotor_spin_signs(params: QuadParams) -> np.ndarray:
    """``s_i = +-1`` per rotor, ``+1`` meaning CCW about ``+z_b`` (formula M-4)."""
    return np.array([int(rotor.spin) for rotor in params.frame.rotors], dtype=float)


@dataclass(frozen=True, slots=True)
class RotorForces:
    """Per-rotor aerodynamic output of the motor/propeller model.

    Frames and units (formulas M-2..M-6):

    * ``thrust_N`` - per-rotor thrust, along ``+z_b`` (Body FLU), N
    * ``drag_torque_Nm`` - per-rotor drag-torque **magnitude**, N*m
    * ``yaw_torque_body_Nm`` - per-rotor signed reaction about ``+z_b``, N*m
    * ``total_thrust_N`` - collective thrust ``T``, N
    * ``total_yaw_torque_body_Nm`` - ``tau_z`` from the drag reactions, N*m
    * ``above_omega_max`` - per-rotor flag: the command exceeds the speed ceiling
    * ``below_omega_min`` - per-rotor flag: the command is under the speed floor
    """

    thrust_N: np.ndarray
    drag_torque_Nm: np.ndarray
    yaw_torque_body_Nm: np.ndarray
    total_thrust_N: float
    total_yaw_torque_body_Nm: float
    above_omega_max: np.ndarray
    below_omega_min: np.ndarray

    @property
    def is_saturated(self) -> bool:
        """Whether any rotor is outside its speed window (formula M-10)."""
        return bool(np.any(self.above_omega_max) or np.any(self.below_omega_min))


def rotor_thrust_N(rotor_speed_squared_radps2: np.ndarray, params: QuadParams) -> np.ndarray:
    """``T_i = k_T n_i`` per rotor (formulas M-2 / M-19), N."""
    return params.motor.thrust_coefficient_kT_N_per_radps2 * _as_speed_squared(
        rotor_speed_squared_radps2
    )


def rotor_drag_torque_Nm(rotor_speed_squared_radps2: np.ndarray, params: QuadParams) -> np.ndarray:
    """``Q_i = k_Q n_i`` per rotor, as a **magnitude** (formula M-3), N*m."""
    return params.motor.torque_coefficient_kQ_Nm_per_radps2 * _as_speed_squared(
        rotor_speed_squared_radps2
    )


def yaw_torque_from_drag_Nm(
    rotor_speed_squared_radps2: np.ndarray, params: QuadParams
) -> np.ndarray:
    """Per-rotor reaction torque about ``+z_b``: ``-s_i k_Q n_i`` (formulas M-4/M-6).

    The minus sign is angular-momentum conservation: a rotor spinning CCW about
    ``+z_b`` pushes the body CW.
    """
    return -rotor_spin_signs(params) * rotor_drag_torque_Nm(rotor_speed_squared_radps2, params)


def collective_thrust_N(rotor_speed_squared_radps2: np.ndarray, params: QuadParams) -> float:
    """``T = k_T sum_i n_i`` (formula M-5), N."""
    return float(np.sum(rotor_thrust_N(rotor_speed_squared_radps2, params)))


def rotor_forces(rotor_speed_squared_radps2: np.ndarray, params: QuadParams) -> RotorForces:
    """Evaluate the whole motor model for a rotor-speed-squared command.

    Never clamps. Saturation is reported through ``above_omega_max`` /
    ``below_omega_min`` so a caller can decide (formula M-10 is applied only by
    :func:`saturate_rotor_speed_squared`, explicitly).
    """
    command = _as_speed_squared(rotor_speed_squared_radps2)
    if command.size != params.frame.rotor_count:
        raise MotorModelError(
            f"expected {params.frame.rotor_count} rotor commands, got {command.size}"
        )
    thrust = rotor_thrust_N(command, params)
    drag = rotor_drag_torque_Nm(command, params)
    yaw = yaw_torque_from_drag_Nm(command, params)
    upper = float(params.motor.omega_max_radps) ** 2
    lower = float(params.motor.omega_min_radps) ** 2
    return RotorForces(
        thrust_N=thrust,
        drag_torque_Nm=drag,
        yaw_torque_body_Nm=yaw,
        total_thrust_N=float(np.sum(thrust)),
        total_yaw_torque_body_Nm=float(np.sum(yaw)),
        above_omega_max=command > upper * (1.0 + MAX_THRUST_TOLERANCE),
        below_omega_min=command < lower * (1.0 - MAX_THRUST_TOLERANCE),
    )


@dataclass(frozen=True, slots=True)
class SaturationResult:
    """Outcome of applying the speed limits explicitly (formula M-10).

    ``was_limited`` is reported, never swallowed: a silent clamp would hide the
    fact that the commanded wrench was not delivered (rulings AS-4 / AS-5).
    """

    command_radps2: np.ndarray
    clamped_radps2: np.ndarray
    clamped_low: np.ndarray
    clamped_high: np.ndarray

    @property
    def was_limited(self) -> bool:
        return bool(np.any(self.clamped_low) or np.any(self.clamped_high))


def saturate_rotor_speed_squared(
    rotor_speed_squared_radps2: np.ndarray, params: QuadParams
) -> SaturationResult:
    """Apply the physical speed window ``n in [omega_min^2, omega_max^2]`` (M-10).

    This is the *actuator's* limit, distinct from the allocator's SA-3 policy: a
    successful allocation already satisfies this window
    (``docs/theory/mixer_model.md`` formula X-17), so this function should be a
    no-op on the allocator's output. It exists for the hardware-limit path and to
    make the limit testable (S-33).
    """
    command = _as_speed_squared(rotor_speed_squared_radps2)
    lower = float(params.motor.omega_min_radps) ** 2
    upper = float(params.motor.omega_max_radps) ** 2
    clamped = np.clip(command, lower, upper)
    return SaturationResult(
        command_radps2=command,
        clamped_radps2=clamped,
        clamped_low=command < lower,
        clamped_high=command > upper,
    )


# ---------------------------------------------------------------------------
# Derived quantities (parameter_management.md §6: computed, never stored)
# ---------------------------------------------------------------------------
def torque_to_thrust_ratio_m(params: QuadParams) -> float:
    """``rho_TQ = k_Q / k_T``; its unit is a length (formula M-7)."""
    return (
        params.motor.torque_coefficient_kQ_Nm_per_radps2
        / params.motor.thrust_coefficient_kT_N_per_radps2
    )


def max_collective_thrust_N(params: QuadParams) -> float:
    """``T_max = N k_T omega_max^2`` (formula M-12), N."""
    return float(
        params.frame.rotor_count
        * params.motor.thrust_coefficient_kT_N_per_radps2
        * params.motor.omega_max_radps**2
    )


def thrust_to_weight_ratio(params: QuadParams) -> float:
    """``TWR = T_max / (m g)`` (formula M-9), dimensionless."""
    weight = params.body.mass_kg * params.environment.gravity_mps2
    return max_collective_thrust_N(params) / weight


def hover_rotor_speed_squared_radps2(params: QuadParams) -> float:
    """``n_hover = m g / (N k_T)`` (formulas D-22 / X-16 / X-15)."""
    return (
        params.body.mass_kg
        * params.environment.gravity_mps2
        / (params.frame.rotor_count * params.motor.thrust_coefficient_kT_N_per_radps2)
    )


def hover_rotor_speed_radps(params: QuadParams) -> float:
    """``omega_hover = sqrt(m g / (N k_T))`` (formula D-22), rad/s."""
    return float(np.sqrt(hover_rotor_speed_squared_radps2(params)))


def hover_command(params: QuadParams) -> float:
    """Normalised hover command, the inverse of formula M-13 (formula M-15).

    ``u_hover = (omega_hover - omega_min) / (omega_max - omega_min)``.
    Parameter check V11 requires this to lie inside the configured command bounds;
    if it does not, the vehicle cannot hover at all.
    """
    span = params.motor.omega_max_radps - params.motor.omega_min_radps
    if span <= 0.0:
        raise MotorModelError(
            "omega_max must exceed omega_min to invert the command mapping (M-13)"
        )
    return float((hover_rotor_speed_radps(params) - params.motor.omega_min_radps) / span)


def rotor_speed_from_command(command: np.ndarray, params: QuadParams) -> np.ndarray:
    """Normalised command to rotor speed, ``omega = omega_min + u (omega_max - omega_min)``.

    Formula M-13. Note that thrust is **quadratic** in the command (formula M-14),
    which is why the control chain uses ``n`` rather than ``u`` downstream.
    """
    normalised = np.asarray(command, dtype=float).reshape(-1)
    span = params.motor.omega_max_radps - params.motor.omega_min_radps
    return params.motor.omega_min_radps + normalised * span


def rotor_speed_squared_from_command(command: np.ndarray, params: QuadParams) -> np.ndarray:
    """Normalised command to ``n = omega^2`` (formulas M-13 with M-19)."""
    return rotor_speed_from_command(command, params) ** 2
