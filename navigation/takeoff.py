"""Optional, certified takeoff thrust scheduling; never alters actuator/plant state."""

import math

import numpy as np

from controllers.reference import AttitudeReference, OuterLoopCommand


def startup_duration(settings):
    if settings is None:
        return 0.0
    if settings.get("model") not in {
        "CERTIFIED_QUINTIC_THRUST_V1",
        "CERTIFIED_COLLECTIVE_SPOOLUP_V2",
    }:
        raise ValueError("Unknown takeoff startup model")
    duration = float(settings["duration_s"])
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError("Startup duration must be finite and positive")
    return duration


def startup_command(settings, elapsed_s, mass_kg, gravity_mps2):
    """Exclusive thrust owner before climb; the position integrators have not run.

    Schedule hover thrust with zero endpoint slope/curvature. V2 uses collective
    feedforward before handing over to both inner and position controllers; V1
    retains the failed historical simultaneous inner-control development path.
    No measured contact force, true pose or actual rotor speed is consulted.
    """
    duration = startup_duration(settings)
    if duration == 0 or elapsed_s >= duration - 1e-10:
        return None
    if elapsed_s < -1e-10:
        raise ValueError("Startup cannot precede corridor certification")
    u = float(np.clip(elapsed_s / duration, 0, 1))
    fraction = u**3 * (10 + u * (-15 + 6 * u))
    return OuterLoopCommand(
        attitude_reference=AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0])),
        total_thrust_N=mass_kg * gravity_mps2 * fraction,
    )
