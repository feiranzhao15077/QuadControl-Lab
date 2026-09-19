"""Experiment and verification layer (L5).

Depends on every layer and is imported by none of them (architecture rule A5):
production code must never import from here.

``closed_loop_verification`` is the minimal closed-loop entry point added in
Phase 3B-3c. It composes the frozen controller chain, the frozen mixer, the frozen
motor model and the frozen state equation, and records what happened - it defines no
control law and no physics of its own.
"""

from __future__ import annotations

from experiments.closed_loop_verification import (
    ClosedLoopLog,
    ClosedLoopStep,
    ClosedLoopVerification,
    QuaternionHealth,
)

__all__ = [
    "ClosedLoopLog",
    "ClosedLoopStep",
    "ClosedLoopVerification",
    "QuaternionHealth",
]
