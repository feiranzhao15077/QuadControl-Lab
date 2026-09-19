"""State-layer error types.

Kept in a separate module so that :mod:`core.state.quaternion` and
:mod:`core.state.state` can both raise them without importing each other.
"""

from __future__ import annotations

__all__ = ["QuaternionError", "StateError"]


class StateError(ValueError):
    """A state vector, quaternion or attitude operation received invalid input.

    Subclasses :class:`ValueError` because every failure mode in this layer is a
    bad *value* (wrong shape, non-finite entry, non-unit quaternion), not an I/O or
    configuration problem.
    """


class QuaternionError(StateError):
    """An attitude quaternion is invalid: wrong shape, non-finite, or not unit.

    ``docs/theory/coordinate_convention.md`` C-13 requires ``||q|| = 1``, and
    C-9's matrix expansion is only a rotation under that constraint. Rescaling
    silently would hide drift that the validation plan requires us to monitor
    (M-06), so the utilities raise instead.
    """
