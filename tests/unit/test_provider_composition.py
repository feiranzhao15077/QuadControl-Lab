"""Unit tests for the Phase 6-6-6-a provider composition skeleton."""

from __future__ import annotations

import ast
import inspect
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    ControllerObservation,
    ImuMeasurement,
    ObservationProviderProtocol,
    ObservationProviderStatus,
    ObservationSource,
    ObservationValidity,
)
from core.state import stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError, EstimatorProtocol
from estimation.provider_composition import (
    EstimatedObservationProvider,
    IdealBenchmarkObservationProvider,
    ObservationCompositionRoot,
    ObservationProviderFactory,
    ProviderCompositionError,
)

pytestmark = pytest.mark.unit

GRAVITY = 9.80665


def _measurement(
    time_s: float,
    *,
    angular_velocity_body_radps: np.ndarray | None = None,
    specific_force_body_mps2: np.ndarray | None = None,
) -> ImuMeasurement:
    return ImuMeasurement(
        time_s=time_s,
        angular_velocity_body_radps=(
            np.zeros(3)
            if angular_velocity_body_radps is None
            else angular_velocity_body_radps
        ),
        specific_force_body_mps2=(
            np.array([0.0, 0.0, GRAVITY])
            if specific_force_body_mps2 is None
            else specific_force_body_mps2
        ),
    )


class _InvalidObservationEstimator:
    """Estimator double that returns an explicit invalid estimated observation."""

    def __init__(self) -> None:
        self._status = ObservationProviderStatus.UNINITIALIZED

    @property
    def status(self) -> ObservationProviderStatus:
        return self._status

    def initialize(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        del time_s
        self._status = ObservationProviderStatus.READY
        return self._observation(measurement.time_s)

    def update(
        self,
        measurement: ImuMeasurement,
        time_s: float | None = None,
    ) -> ControllerObservation:
        del time_s
        if self._status is not ObservationProviderStatus.READY:
            raise EstimatorContractError("explicit initialize is required")
        return self._observation(measurement.time_s)

    def reset(self) -> None:
        self._status = ObservationProviderStatus.UNINITIALIZED

    @staticmethod
    def _observation(timestamp: float) -> ControllerObservation:
        return ControllerObservation(
            state=stationary_state(),
            timestamp=timestamp,
            validity=False,
            source=ObservationSource.ESTIMATED,
            field_validity=ObservationValidity.all_invalid(),
        )


def _run_estimated_provider(
    measurements: list[ImuMeasurement],
) -> list[ControllerObservation]:
    provider = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)
    assert isinstance(provider, EstimatedObservationProvider)
    observations = [provider.initialize(measurements[0])]
    observations.extend(provider.update(measurement) for measurement in measurements[1:])
    return observations


def test_factory_creates_two_explicit_source_bound_providers() -> None:
    benchmark = ObservationProviderFactory.create_provider(ObservationSource.IDEAL_BENCHMARK)
    estimated = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)

    assert isinstance(benchmark, IdealBenchmarkObservationProvider)
    assert isinstance(estimated, EstimatedObservationProvider)
    assert isinstance(benchmark, ObservationProviderProtocol)
    assert isinstance(estimated, ObservationProviderProtocol)
    assert benchmark.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated.source is ObservationSource.ESTIMATED


def test_factory_requires_an_explicit_non_fake_source() -> None:
    with pytest.raises(TypeError, match="explicit ObservationSource"):
        ObservationProviderFactory.create_provider("ESTIMATED")  # type: ignore[arg-type]

    with pytest.raises(ProviderCompositionError, match="TEST_FAKE"):
        ObservationProviderFactory.create_provider(ObservationSource.TEST_FAKE)


def test_benchmark_provider_lifecycle_and_full_validity() -> None:
    provider = ObservationProviderFactory.create_provider(ObservationSource.IDEAL_BENCHMARK)
    assert isinstance(provider, IdealBenchmarkObservationProvider)
    state = stationary_state(altitude_m=2.0)

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(ProviderCompositionError, match="explicit initialize"):
        provider.update(state, time_s=0.0)

    initialized = provider.initialize(state, time_s=0.0)
    assert initialized.state is state
    assert initialized.source is ObservationSource.IDEAL_BENCHMARK
    assert initialized.validity is True
    assert initialized.field_validity == ObservationValidity.all_valid()
    assert provider.status.value == ObservationProviderStatus.READY.value

    updated = provider.update(stationary_state(altitude_m=3.0), time_s=0.1)
    assert updated.timestamp == 0.1
    assert updated.validity is True
    assert updated.source is ObservationSource.IDEAL_BENCHMARK

    provider.reset()
    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(ProviderCompositionError, match="explicit initialize"):
        provider.update(state, time_s=0.2)


def test_estimated_provider_lifecycle_and_partial_validity() -> None:
    provider = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)
    assert isinstance(provider, EstimatedObservationProvider)
    first = _measurement(0.0)
    second = _measurement(0.01, angular_velocity_body_radps=np.array([0.1, 0.0, 0.0]))

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        provider.update(first)

    initialized = provider.initialize(first)
    updated = provider.update(second)

    assert initialized.source is ObservationSource.ESTIMATED
    assert updated.source is ObservationSource.ESTIMATED
    assert initialized.validity is False
    assert updated.validity is False
    assert initialized.field_validity is not None
    assert initialized.field_validity.position.value == "INVALID"
    assert initialized.field_validity.velocity.value == "INVALID"
    assert initialized.field_validity.attitude.value == "VALID"
    assert initialized.field_validity.angular_velocity.value == "VALID"
    assert provider.status.value == ObservationProviderStatus.READY.value

    provider.reset()
    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        provider.update(second)


def test_source_is_immutable_after_provider_creation() -> None:
    benchmark = ObservationProviderFactory.create_provider(ObservationSource.IDEAL_BENCHMARK)
    estimated = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)
    root = ObservationCompositionRoot(ObservationSource.ESTIMATED)

    with pytest.raises(AttributeError):
        object.__setattr__(benchmark, "source", ObservationSource.ESTIMATED)
    with pytest.raises(AttributeError):
        object.__setattr__(estimated, "source", ObservationSource.IDEAL_BENCHMARK)
    with pytest.raises(AttributeError):
        object.__setattr__(root, "source", ObservationSource.IDEAL_BENCHMARK)

    assert benchmark.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated.source is ObservationSource.ESTIMATED
    assert root.source is ObservationSource.ESTIMATED
    assert root.create_provider() is root.create_provider()


def test_estimated_failure_is_propagated_without_benchmark_fallback() -> None:
    provider = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)
    assert isinstance(provider, EstimatedObservationProvider)
    provider.initialize(_measurement(0.0))
    invalid_measurement = _measurement(
        0.01,
        specific_force_body_mps2=np.zeros(3),
    )

    with pytest.raises(EstimatorContractError, match="specific force norm"):
        provider.update(invalid_measurement)

    assert provider.source is ObservationSource.ESTIMATED
    assert provider.status is ObservationProviderStatus.READY


def test_invalid_estimated_observation_is_preserved_without_fallback() -> None:
    provider = EstimatedObservationProvider(_InvalidObservationEstimator())

    observation = provider.initialize(_measurement(0.0))

    assert observation.source is ObservationSource.ESTIMATED
    assert observation.validity is False
    assert observation.field_validity == ObservationValidity.all_invalid()
    assert provider.status is ObservationProviderStatus.READY


def test_estimated_provider_rejects_truth_input_and_has_no_sensor_or_controller_dependency(
) -> None:
    provider = ObservationProviderFactory.create_provider(ObservationSource.ESTIMATED)
    assert isinstance(provider, EstimatedObservationProvider)

    with pytest.raises(EstimatorContractError, match="ImuMeasurement"):
        provider.initialize(stationary_state(), time_s=0.0)  # type: ignore[arg-type]

    provider_signature = inspect.signature(EstimatedObservationProvider)
    assert tuple(provider_signature.parameters) == ("estimator",)

    repository_root = Path(__file__).resolve().parents[2]
    composition_path = repository_root / "estimation" / "provider_composition.py"
    tree = ast.parse(composition_path.read_text(encoding="utf-8"))
    imported_roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            imported_roots.add(node.module.split(".", maxsplit=1)[0])

    assert "simulation" not in imported_roots
    assert "controllers" not in imported_roots
    assert "experiments" not in imported_roots


def test_factory_estimated_replay_is_deterministic() -> None:
    measurements = [
        _measurement(0.0),
        _measurement(0.01, angular_velocity_body_radps=np.array([0.1, -0.2, 0.05])),
        _measurement(0.02, angular_velocity_body_radps=np.array([0.0, 0.1, -0.1])),
    ]

    first = _run_estimated_provider(measurements)
    second = _run_estimated_provider(measurements)

    for left, right in zip(first, second, strict=True):
        np.testing.assert_array_equal(left.state.as_vector(), right.state.as_vector())
        assert left.timestamp == right.timestamp
        assert left.validity == right.validity
        assert left.source is right.source
        assert left.field_validity == right.field_validity


def test_factory_injects_estimator_without_provider_constructing_one() -> None:
    estimator: EstimatorProtocol = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    provider = ObservationProviderFactory.create_provider(
        ObservationSource.ESTIMATED,
        estimator=estimator,
    )

    assert isinstance(provider, EstimatedObservationProvider)
    assert provider.initialize(_measurement(0.0)).source is ObservationSource.ESTIMATED
