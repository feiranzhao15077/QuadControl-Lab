"""Validation-only failure record for a future persistent formal experiment."""

from __future__ import annotations

from dataclasses import dataclass

from experiments.simulation.paired_logging import PairedAudit
from experiments.simulation.paired_run_descriptor import PairRunDescriptor

__all__ = ["FormalFailureRecord"]


@dataclass(frozen=True, slots=True)
class FormalFailureRecord:
    """Preserve descriptor provenance and audit even when no trajectory exists."""

    descriptor: PairRunDescriptor
    audit: PairedAudit

    def __post_init__(self) -> None:
        if self.audit.fallback_count != 0:
            raise ValueError("formal failure record cannot contain fallback")
        if not self.audit.failure_reason:
            raise ValueError("formal failure record requires a failure reason")
        event = self.audit.failure_event
        if event is not None and event.arm is not self.descriptor.observation_source:
            raise ValueError("failure event source does not match descriptor")
