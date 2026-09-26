"""Emit a short deterministic execution signature in the selected source checkout.

The parent Gate A/B tests pass this source through ``python -c`` in each checkout.
This file does not run the Phase 3.7.5 Layer A or Layer B mechanism cases.
"""

from __future__ import annotations

import json
import runpy
import sys
from dataclasses import fields, is_dataclass
from enum import Enum
from pathlib import Path

import numpy as np

from core.params import ParamLoader
from core.state import stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.provider_composition import EstimatedObservationProvider
from tests.fixtures import synthetic_param_mapping

_fixture = runpy.run_path(
    str(Path.cwd() / "tests/integration/test_estimated_attitude_short_closed_loop.py")
)
_assembly = _fixture["_assembly"]
_spec = _fixture["_spec"]


def _plain(value: object) -> object:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value) and not isinstance(value, type):
        return {item.name: _plain(getattr(value, item.name)) for item in fields(value)}
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, np.generic):
        return value.item()
    return value


def _run(mode: str) -> dict[str, object]:
    params = ParamLoader().from_mapping(synthetic_param_mapping())
    experiment, _, controller, sensor = _assembly(params)
    estimator = experiment._provider._estimator
    if mode == "on":
        estimator = MinimalAttitudeEstimator(
            gravity_mps2=params.environment.gravity_mps2, diagnostics_enabled=True
        )
        experiment._provider = EstimatedObservationProvider(estimator)
        experiment._estimator = estimator
    calls = {"sensor": 0, "acceleration": 0, "initialize": 0, "update": 0}
    original_sample = sensor.sample
    original_evaluate = experiment._acceleration.evaluate
    original_initialize = estimator.initialize
    original_update = estimator.update

    def sample(**kwargs):
        calls["sensor"] += 1
        return original_sample(**kwargs)

    def evaluate(**kwargs):
        calls["acceleration"] += 1
        return original_evaluate(**kwargs)

    def initialize(*args, **kwargs):
        calls["initialize"] += 1
        return original_initialize(*args, **kwargs)

    def update(*args, **kwargs):
        calls["update"] += 1
        return original_update(*args, **kwargs)

    sensor.sample = sample
    experiment._acceleration.evaluate = evaluate
    estimator.initialize = initialize
    estimator.update = update
    result = experiment.run(spec=_spec(), initial_state=stationary_state(altitude_m=2.0))
    signature = {
        "states": [outcome.state for outcome in result.simulation.outcomes],
        "steps": [outcome.step for outcome in result.simulation.outcomes],
        "events": [(outcome.sampled, outcome.controlled) for outcome in result.simulation.outcomes],
        "observations": result.observations,
        "views": result.accepted_views,
        "controls": result.controls,
        "control_traces": result.control_traces,
        "actuator_states": [context.previous_held_plant_input for context in result.contexts],
        "context_alignment": [
            (context.time_s, context.physics_step_index, context.committed_state_step_index,
             context.held_input_step_index)
            for context in result.contexts
        ],
        "counts": {**calls, "controller": controller.step_count},
        "sensor_rng": sensor._generator.bit_generator.state,
    }
    if mode == "on":
        assert len(result.diagnostic_events) == result.simulation.steps
        for index, (record, context) in enumerate(
            zip(result.diagnostic_events, result.contexts, strict=True)
        ):
            assert record.snapshot.sample_index == context.physics_step_index == index
            assert record.snapshot.timestamp == context.time_s
            assert record.committed_state_step_index == index
            assert record.held_input_step_index == index - 1
    else:
        assert not getattr(result, "diagnostic_events", ())

    failed_experiment, _, failed_controller, _ = _assembly(params, hover=False)
    failed_estimator = failed_experiment._provider._estimator
    if mode == "on":
        failed_estimator = MinimalAttitudeEstimator(
            gravity_mps2=params.environment.gravity_mps2, diagnostics_enabled=True
        )
        failed_experiment._provider = EstimatedObservationProvider(failed_estimator)
        failed_experiment._estimator = failed_estimator
    try:
        failed_experiment.run(spec=_spec(steps=2), initial_state=stationary_state())
    except Exception as error:
        signature["failure"] = {
            "type": type(error).__qualname__,
            "message": str(error),
            "controller_calls": failed_controller.step_count,
            "estimator_status": failed_estimator.status.value,
        }
    else:
        raise AssertionError("invalid t0 sample must still abort")
    return signature


print(json.dumps(_plain(_run(sys.argv[1])), sort_keys=True, allow_nan=False))
