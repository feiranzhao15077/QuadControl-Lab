"""Phase 3.1 declarations and pre-run parity only; no runner is executed."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest

from core.contracts import ObservationSource
from core.params import QuadParams, SimulationParams
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.estimated_attitude_loop import ESTIMATED_ATTITUDE_LOOP
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    assert_pair_parity,
    build_paired_experiments,
)
from experiments.simulation.paired_protocol import PairedLogSchema, PairedObservationProtocol

pytestmark = pytest.mark.unit


def _pair(params: QuadParams, simulation_params: SimulationParams):
    config = PairedExperimentConfig(
        params=params,
        simulation_params=simulation_params,
        scenario=BaselineScenario.HOVER,
    )
    return build_paired_experiments(config)


def test_one_configuration_builds_both_arms_without_running_them(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    ideal, estimated = _pair(params, simulation_params)
    assert_pair_parity(ideal, estimated)
    assert ideal.config is estimated.config
    assert ideal.spec is estimated.spec
    assert ideal.initial_state is estimated.initial_state
    assert ideal.reference is estimated.reference
    assert ideal.seed == estimated.seed == simulation_params.random_seed
    assert ideal.plant._params is estimated.plant._params is params
    assert ideal.controller.step_count == estimated.controller.step_count == 0


@pytest.mark.parametrize("mismatch", ["dt", "horizon", "seed", "controller", "plant"])
def test_non_source_mismatch_is_rejected_before_execution(
    params: QuadParams, simulation_params: SimulationParams, mismatch: str
) -> None:
    ideal, estimated = _pair(params, simulation_params)
    if mismatch == "dt":
        changed = replace(estimated, spec=replace(estimated.spec, dt_physics_s=0.002))
    elif mismatch == "horizon":
        changed = replace(estimated, spec=replace(estimated.spec, duration_s=0.02))
    elif mismatch == "seed":
        changed = replace(estimated, seed=estimated.seed + 1)
    elif mismatch == "controller":
        changed = replace(estimated, controller=ideal.controller)
    else:
        changed = replace(estimated, plant=ideal.plant)
    with pytest.raises(ValueError):
        assert_pair_parity(ideal, changed)
    assert ideal.controller.step_count == estimated.controller.step_count == 0


def test_source_mapping_is_mode_specific_and_fallback_is_illegal() -> None:
    protocol = PairedObservationProtocol()
    assert protocol.independent_variables == ("observation_source",)
    assert protocol.fallback_enabled is False
    protocol.require_source(
        mode="IDEAL_BENCHMARK", source=ObservationSource.IDEAL_BENCHMARK
    )
    protocol.require_source(mode=ESTIMATED_ATTITUDE_LOOP, source=ObservationSource.ESTIMATED)
    with pytest.raises(ValueError, match="source"):
        protocol.require_source(
            mode=ESTIMATED_ATTITUDE_LOOP, source=ObservationSource.IDEAL_BENCHMARK
        )
    with pytest.raises(ValueError, match="source"):
        protocol.require_source(mode="IDEAL_BENCHMARK", source=ObservationSource.ESTIMATED)
    with pytest.raises(ValueError, match="fallback"):
        PairedObservationProtocol(fallback_enabled=True)
    with pytest.raises(ValueError, match="independent variable"):
        PairedObservationProtocol(independent_variables=("controller_gains",))


def test_required_log_fields_and_documented_independent_variable() -> None:
    schema = PairedLogSchema()
    assert set(schema.meta) >= {
        "experiment_id", "source", "config_hash", "code_revision",
        "code_tree_sha256", "worktree_dirty",
        "environment_fingerprint",
    }
    assert set(schema.observation) >= {
        "source", "timestamp", "sample_index", "attitude", "angular_velocity", "observation_age"
    }
    assert set(schema.control) >= {
        "controller_output", "mixer_output", "actuator_command"
    }
    assert set(schema.plant_truth) >= {"true_attitude", "true_angular_velocity"}
    assert set(schema.audit) >= {
        "invalid_observation_count",
        "rejected_observation_count",
        "fallback_count",
        "source_transition",
    }
    with pytest.raises(ValueError, match="observation log schema"):
        PairedLogSchema(observation=("source",))

    document = (
        Path(__file__).resolve().parents[2]
        / "docs/experiments/phase3_ideal_vs_estimated_paired_protocol.md"
    ).read_text(encoding="utf-8")
    assert "The independent variable is exactly `observation_source`" in document
    assert "Historical Phase 3.1 design snapshot" in document
