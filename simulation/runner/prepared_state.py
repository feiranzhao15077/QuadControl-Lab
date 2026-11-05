"""Reuse the validated norm of an immutable RK stage; retain core rotation algebra."""

from dataclasses import FrozenInstanceError

import numpy as np

from core.state import QuadState
from core.state.errors import StateError
from simulation.runner.assembly import _SharedStageState


class PreparedStageState(_SharedStageState):
    __slots__ = ("_snapshot_norm",)

    def __setattr__(self, name, value):
        raise FrozenInstanceError(f"cannot assign to field {name!r}")

    @classmethod
    def _compact_snapshot(cls, vector):
        array = np.asarray(vector, dtype=float).reshape(-1)
        if array.shape != (13,):
            return cls.from_vector(vector)
        frozen = np.frombuffer(array.tobytes(), dtype=float)
        if not np.isfinite(frozen).all():
            return cls.from_vector(frozen)
        attitude = frozen[6:10]
        norm = float(np.linalg.norm(attitude))
        if norm <= 0.0:
            raise StateError(
                "attitude_wb has zero norm: no attitude can be recovered from it (C-13)"
            )
        state = object.__new__(cls)
        object.__setattr__(state, "position_world_m", frozen[:3])
        object.__setattr__(state, "velocity_world_mps", frozen[3:6])
        object.__setattr__(state, "attitude_wb", attitude)
        object.__setattr__(state, "angular_velocity_body_radps", frozen[10:13])
        object.__setattr__(state, "_snapshot_norm", norm)
        return state

    @property
    def _unit_attitude(self):
        norm = getattr(self, "_snapshot_norm", None)
        if norm is None:
            # Ordinary dataclass construction still follows the original checks.
            return QuadState._unit_attitude.fget(self)
        return self.attitude_wb / norm
