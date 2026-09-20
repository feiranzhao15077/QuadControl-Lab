"""Regression checks for the approved Phase 6 benchmark observation boundary."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from core.contracts import ObservationSource

pytestmark = pytest.mark.regression

_RESULT_ROOT = Path("results/phase6_baseline")


@pytest.mark.parametrize("scenario", ["hover", "attitude_step"])
def test_existing_baseline_provenance_remains_explicit(scenario: str) -> None:
    experiment_path = _RESULT_ROOT / scenario / "experiment.json"
    events_path = _RESULT_ROOT / scenario / "events.json"

    experiment = json.loads(experiment_path.read_text(encoding="utf-8"))
    events = json.loads(events_path.read_text(encoding="utf-8"))

    assert experiment["fixed_parameters"]["observation_source"] == (
        ObservationSource.IDEAL_BENCHMARK.value
    )
    assert {item["source"] for item in events["observations"]} == {
        ObservationSource.IDEAL_BENCHMARK.value
    }


def test_baseline_results_are_not_relabelled_as_sensor_or_estimator_feedback() -> None:
    for scenario in ("hover", "attitude_step"):
        experiment_path = _RESULT_ROOT / scenario / "experiment.json"
        experiment = json.loads(experiment_path.read_text(encoding="utf-8"))

        assert experiment["fixed_parameters"]["observation_source"] != (
            ObservationSource.ESTIMATED.value
        )
