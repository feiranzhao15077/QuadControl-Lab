"""Motor-model error types."""

from __future__ import annotations

__all__ = ["MotorModelError"]


class MotorModelError(ValueError):
    """The motor model received an input it cannot represent.

    Used for a negative rotor-speed-squared command: ``n = omega^2`` cannot be
    negative, so a negative value means the allocator emitted something it must
    never emit. The model raises loudly instead of clamping, because silently
    repairing it here would hide an upstream bug and violate the "no silent
    modification" principle (rulings AS-4 / AS-5).
    """
