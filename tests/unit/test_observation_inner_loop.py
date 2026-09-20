"""Unit contracts for the source-bound attitude inner-loop observation path."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AttitudeReference
from core.contracts import (
    ConsumerObservationAdapter,
    ConsumerObservationProfile,
    ImuMeasurement,
    ObservationProviderStatus,
    ObservationSource,
)
from core.dynamics import inertia_tensor_body_kgm2
from core.state import quaternion_from_euler_zyx, stationary_state
from estimation.model import EstimatorContractError
from experiments.simulation.observation_inner_loop import (
    AttitudeInnerLoopObservationPath,
    ObservationPathError,
)
from simulation.sensors import IdealImu

DT_CONTROL_S = 0.01


def _controller(params) -> ControllerPipeline:
    assert params.control.attitude is not None
    assert params.control.rate is not None
    return ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=DT_CONTROL_S,
        ),
    )


def _path(params, source: ObservationSource, *, seed: int = 0, sensor=None):
    return AttitudeInnerLoopObservationPath(
        source=source,
        controller=_controller(params),
        attitude_reference=AttitudeReference(
            q_ref_wb=quaternion_from_euler_zyx(0.0, 0.0, 0.0)
        ),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        dt_control_s=DT_CONTROL_S,
        random_seed=seed,
        sensor=sensor,
    )


def test_estimated_path_accepts_attitude_only_observation_without_truth_identity(
    params,
) -> None:
    truth = stationary_state(altitude_m=1.0)
    result = _path(params, ObservationSource.ESTIMATED).step(
        state=truth,
        time_s=0.0,
    )

    assert result.adapted.accepted
    assert result.observation.source is ObservationSource.ESTIMATED
    assert result.observation.validity is False
    assert result.adapted.state_view is not None
    assert result.adapted.state_view.state is not truth
    assert result.adapted.state_view.field_validity.attitude.value == "VALID"
    assert result.adapted.state_view.field_validity.angular_velocity.value == "VALID"
    assert result.adapted.state_view.field_validity.position.value == "INVALID"
    assert result.adapted.state_view.field_validity.velocity.value == "INVALID"
    assert result.control_step.step_index == 0


def test_benchmark_path_remains_full_and_explicit(params) -> None:
    path = _path(params, ObservationSource.IDEAL_BENCHMARK)
    assert path.provider_status.value == ObservationProviderStatus.UNINITIALIZED.value
    truth = stationary_state(altitude_m=1.0)
    result = path.step(
        state=truth,
        time_s=0.0,
    )

    status_after_step = path.provider_status
    assert status_after_step is ObservationProviderStatus.READY
    assert result.adapted.accepted
    assert result.observation.source is ObservationSource.IDEAL_BENCHMARK
    assert result.observation.validity is True
    assert result.adapted.state_view is not None
    assert result.adapted.state_view.field_validity.is_complete


def test_estimated_path_never_falls_back_after_measurement_failure(params) -> None:
    class InvalidOnSecondSample:
        def __init__(self) -> None:
            self._count = 0

        def sample(self, *, state, time_s, acceleration_world_mps2=None):
            del state, acceleration_world_mps2
            self._count += 1
            force = (
                np.array([0.0, 0.0, 9.80665])
                if self._count == 1
                else np.zeros(3)
            )
            return ImuMeasurement(
                time_s=time_s,
                angular_velocity_body_radps=np.zeros(3),
                specific_force_body_mps2=force,
            )

    path = _path(
        params,
        ObservationSource.ESTIMATED,
        sensor=InvalidOnSecondSample(),
    )
    truth = stationary_state()
    path.step(state=truth, time_s=0.0)

    with pytest.raises(EstimatorContractError, match="specific force norm"):
        path.step(state=truth, time_s=DT_CONTROL_S)

    assert path.source is ObservationSource.ESTIMATED


def test_timestamp_is_continuous_and_time_regression_fails(params) -> None:
    path = _path(params, ObservationSource.ESTIMATED)
    truth = stationary_state()
    first = path.step(state=truth, time_s=0.0)
    second = path.step(state=truth, time_s=DT_CONTROL_S)

    assert first.observation.timestamp == 0.0
    assert second.observation.timestamp == DT_CONTROL_S
    assert path.last_timestamp_s == DT_CONTROL_S

    with pytest.raises(ObservationPathError, match="strictly increasing"):
        path.step(state=truth, time_s=DT_CONTROL_S)


def test_partial_estimated_observation_cannot_enter_full_state_consumer(params) -> None:
    path = _path(params, ObservationSource.ESTIMATED)
    result = path.step(state=stationary_state(), time_s=0.0)
    rejected = ConsumerObservationAdapter.adapt(
        result.observation,
        ConsumerObservationProfile.FULL_STATE_OUTER_LOOP,
    )
    assert rejected.accepted is False
    assert rejected.state_view is None


def test_estimated_replay_is_bitwise_equal_for_same_seed(params) -> None:
    def run(seed: int):
        sensor = IdealImu(
            gyro_noise_std_radps=0.001,
            accel_noise_std_mps2=0.001,
            random_seed=seed,
        )
        path = _path(
            params,
            ObservationSource.ESTIMATED,
            seed=seed,
            sensor=sensor,
        )
        truth = stationary_state(altitude_m=1.0)
        return [
            path.step(state=truth, time_s=index * DT_CONTROL_S)
            for index in range(4)
        ]

    first = run(23)
    second = run(23)
    for left, right in zip(first, second, strict=True):
        np.testing.assert_array_equal(
            left.observation.state.as_vector(),
            right.observation.state.as_vector(),
        )
        np.testing.assert_array_equal(
            left.control_step.wrench.as_vector(),
            right.control_step.wrench.as_vector(),
        )
        assert left.observation.timestamp == right.observation.timestamp
        assert left.observation.source is right.observation.source


def test_estimation_source_has_no_reverse_simulation_dependency() -> None:
    repository_root = Path(__file__).resolve().parents[2]
    estimator_source = (
        repository_root / "estimation" / "attitude" / "estimator.py"
    ).read_text(encoding="utf-8")
    provider_source = (
        repository_root / "estimation" / "provider_composition.py"
    ).read_text(encoding="utf-8")

    assert "import simulation" not in estimator_source
    assert "from simulation" not in estimator_source
    assert "import simulation" not in provider_source
    assert "from simulation" not in provider_source
