"""Declarative Phase 3 paired protocol; no runner or simulation behavior lives here."""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from typing import cast

from core.contracts import ObservationSource
from experiments.simulation.estimated_attitude_loop import ESTIMATED_ATTITUDE_LOOP

__all__ = ["PairedLogSchema", "PairedObservationProtocol"]


@dataclass(frozen=True, slots=True)
class PairedLogSchema:
    """Required names for future paired records; this class writes no records."""

    meta: tuple[str, ...] = (
        "experiment_id",
        "source",
        "config_hash",
        "configuration_hash",
        "code_revision",
        "git_revision",
        "code_tree_sha256",
        "worktree_dirty",
        "dirty_state",
        "environment_fingerprint",
    )
    observation: tuple[str, ...] = (
        "source",
        "timestamp",
        "sample_index",
        "attitude",
        "angular_velocity",
        "observation_age",
        "validity",
    )
    control: tuple[str, ...] = (
        "control_step_index",
        "controller_output",
        "mixer_output",
        "actuator_command",
    )
    plant_truth: tuple[str, ...] = (
        "state_index",
        "true_attitude",
        "attitude_truth",
        "true_angular_velocity",
        "angular_velocity_truth",
    )
    audit: tuple[str, ...] = (
        "invalid_observation_count",
        "rejected_observation_count",
        "rejection_count",
        "fallback_count",
        "source_transition",
        "failure_step",
        "failure_reason",
    )

    def __post_init__(self) -> None:
        for schema_field in fields(self):
            group = schema_field.name
            supplied = getattr(self, group)
            required = cast(tuple[str, ...], schema_field.default)
            if not isinstance(supplied, tuple) or not set(required).issubset(supplied):
                raise ValueError(f"{group} log schema omits required fields")
            if any(type(name) is not str or not name for name in supplied):
                raise ValueError(f"{group} log schema contains an invalid field name")
            if len(set(supplied)) != len(supplied):
                raise ValueError(f"{group} log schema contains duplicate fields")


@dataclass(frozen=True, slots=True)
class PairedObservationProtocol:
    """Freeze the source switch and prohibit a truth fallback by construction."""

    independent_variables: tuple[str, ...] = ("observation_source",)
    fallback_enabled: bool = False
    log_schema: PairedLogSchema = field(default_factory=PairedLogSchema)

    def __post_init__(self) -> None:
        if self.independent_variables != ("observation_source",):
            raise ValueError("the only independent variable is observation_source")
        if self.fallback_enabled is not False:
            raise ValueError("paired protocol forbids observation fallback")
        if not isinstance(self.log_schema, PairedLogSchema):
            raise TypeError("log_schema must be PairedLogSchema")

    @staticmethod
    def require_source(*, mode: str, source: ObservationSource) -> None:
        expected = {
            "IDEAL_BENCHMARK": ObservationSource.IDEAL_BENCHMARK,
            ESTIMATED_ATTITUDE_LOOP: ObservationSource.ESTIMATED,
        }
        if mode not in expected or source is not expected[mode]:
            raise ValueError("observation source does not match the paired experiment mode")
