"""Experiment and verification layer (L5).

Depends on every layer and is imported by none of them (architecture rule A5):
production code must never import from here.

``closed_loop_verification`` is the minimal closed-loop entry point added in
Phase 3B-3c. It composes the frozen controller chain, the frozen mixer, the frozen
motor model and the frozen state equation, and records what happened - it defines no
control law and no physics of its own.

``outer_loop_verification`` is the Phase 4-6 counterpart: it closes the **whole** chain
by letting an outer-loop controller own the thrust, which Phase 3B could not exercise
because no outer loop existed. It composes the inner harness (reusing its
verification-only RK4) rather than modifying it, so the ruled Phase 3B-3c artifact is
left untouched.
"""

from __future__ import annotations

from experiments.closed_loop_verification import (
    ClosedLoopLog,
    ClosedLoopStep,
    ClosedLoopVerification,
    QuaternionHealth,
)
from experiments.outer_loop_verification import (
    OuterLoopLog,
    OuterLoopStep,
    OuterLoopVerification,
)

__all__ = [
    "ClosedLoopLog",
    "ClosedLoopStep",
    "ClosedLoopVerification",
    "OuterLoopLog",
    "OuterLoopStep",
    "OuterLoopVerification",
    "QuaternionHealth",
]
