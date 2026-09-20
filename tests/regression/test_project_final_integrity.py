"""Final project-integrity checks for the Phase 6-6-8 closeout."""

from __future__ import annotations

import ast
import json
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    ConsumerObservationAdapter,
    ConsumerObservationProfile,
    ControllerObservation,
    FieldValidity,
    ImuMeasurement,
    ObservationSource,
    ObservationValidity,
)
from core.contracts.observation import ObservationProviderStatus
from core.state import stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError
from estimation.provider_composition import (
    EstimatedObservationProvider,
    ObservationCompositionRoot,
)
from simulation import SimulationClock
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel
from simulation.sensors import IdealImu

pytestmark = pytest.mark.regression

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
_RESULT_ROOTS = (
    _REPOSITORY_ROOT / "results" / "phase6_baseline",
    _REPOSITORY_ROOT / "results" / "phase6_deterministic_robustness",
    _REPOSITORY_ROOT / "results" / "phase6_deterministic_disturbance",
)


def _import_roots(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            roots.add(node.module.split(".", maxsplit=1)[0])
    return roots


def _estimated_attitude_observation() -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(altitude_m=1.0),
        timestamp=0.25,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=ObservationValidity(
            position=FieldValidity.INVALID,
            velocity=FieldValidity.INVALID,
            attitude=FieldValidity.VALID,
            angular_velocity=FieldValidity.VALID,
        ),
    )


def test_core_simulation_sensor_and_estimation_modules_import() -> None:
    """The final architecture's public module boundaries remain importable."""
    assert SimulationClock is not None
    assert RungeKutta4Integrator is not None
    assert FirstOrderRotorModel is not None
    assert IdealImu is not None
    assert MinimalAttitudeEstimator is not None


def test_observation_source_enum_is_explicit_and_complete() -> None:
    assert {source.value for source in ObservationSource} == {
        "ESTIMATED",
        "IDEAL_BENCHMARK",
        "TEST_FAKE",
    }


def test_estimated_provider_never_falls_back_to_ideal_benchmark() -> None:
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    provider = ObservationCompositionRoot(
        ObservationSource.ESTIMATED,
        estimator=estimator,
    ).create_provider()
    assert isinstance(provider, EstimatedObservationProvider)

    provider.initialize(
        ImuMeasurement(
            time_s=0.0,
            angular_velocity_body_radps=np.zeros(3),
            specific_force_body_mps2=np.array([0.0, 0.0, 9.80665]),
        )
    )
    invalid_measurement = ImuMeasurement(
        time_s=0.01,
        angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.zeros(3),
    )

    with pytest.raises(EstimatorContractError):
        provider.update(invalid_measurement)

    assert provider.source is ObservationSource.ESTIMATED
    assert provider.status is ObservationProviderStatus.READY


def test_consumer_adapter_preserves_estimated_partial_observation() -> None:
    observation = _estimated_attitude_observation()

    inner_loop = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )
    outer_loop = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.FULL_STATE_OUTER_LOOP,
    )

    assert inner_loop.accepted is True
    assert inner_loop.source is ObservationSource.ESTIMATED
    assert inner_loop.timestamp == observation.timestamp
    assert inner_loop.validity is False
    assert inner_loop.state_view is not None
    assert inner_loop.state_view.field_validity == observation.field_validity
    assert outer_loop.accepted is False
    assert outer_loop.source is ObservationSource.ESTIMATED
    assert outer_loop.rejection_reason is not None


def test_estimation_has_no_simulation_controller_or_experiment_dependency() -> None:
    estimation_files = sorted(
        path
        for path in (_REPOSITORY_ROOT / "estimation").rglob("*.py")
        if "__pycache__" not in path.parts
    )
    assert estimation_files
    for path in estimation_files:
        imported_roots = _import_roots(path)
        assert "simulation" not in imported_roots, path
        assert "controllers" not in imported_roots, path
        assert "experiments" not in imported_roots, path


def test_controllers_have_no_simulation_dependency() -> None:
    controller_files = sorted(
        path
        for path in (_REPOSITORY_ROOT / "controllers").rglob("*.py")
        if "__pycache__" not in path.parts
    )
    assert controller_files
    for path in controller_files:
        assert "simulation" not in _import_roots(path), path


def test_existing_experiment_artifacts_are_readable() -> None:
    experiment_files = sorted(
        experiment_file
        for result_root in _RESULT_ROOTS
        for experiment_file in result_root.rglob("experiment.json")
    )
    assert experiment_files

    required_artifacts = {"experiment.json", "events.json", "timeseries.csv", "plot_data.csv"}
    for experiment_file in experiment_files:
        artifact_dir = experiment_file.parent
        assert {path.name for path in artifact_dir.iterdir()} >= required_artifacts
        experiment = json.loads(experiment_file.read_text(encoding="utf-8"))
        events = json.loads((artifact_dir / "events.json").read_text(encoding="utf-8"))
        assert experiment["fixed_parameters"]["observation_source"] == (
            ObservationSource.IDEAL_BENCHMARK.value
        )
        assert isinstance(events, dict)
        assert (artifact_dir / "timeseries.csv").read_text(encoding="utf-8")
        assert (artifact_dir / "plot_data.csv").read_text(encoding="utf-8")


def test_final_project_documents_are_present() -> None:
    project_docs = (
        "quadcontrol_final_status.md",
        "quadcontrol_architecture.md",
        "validation_summary.md",
    )
    for document in project_docs:
        assert (_REPOSITORY_ROOT / "docs" / "project" / document).is_file()

    readme = (_REPOSITORY_ROOT / "README.md").read_text(encoding="utf-8")
    assert "deterministic experiment infrastructure" in readme
    assert "IDEAL_BENCHMARK" in readme
    assert "ESTIMATED" in readme
