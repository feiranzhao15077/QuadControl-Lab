"""Layer A fixture and offline-rule tests; never execute the 201-event run."""

from __future__ import annotations

from dataclasses import replace
from inspect import signature

import numpy as np
import pytest

from core.state.quaternion import quaternion_from_euler_zyx, rotate_world_to_body
from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot, MinimalAttitudeEstimator
from experiments.simulation.layer_a_controlled_input import (
    CORRECTION_GAIN_S,
    DT_S,
    GRAVITY_MPS2,
    LAYER_A1_GRAVITY_CONSISTENT,
    LAYER_A2_BODY_Z_DIRECTION,
    ROLL_BUDGET_NOT_APPLICABLE,
    LayerACriterionInputs,
    LayerADescriptor,
    check_update_formula,
    evaluate_layer_a_criteria,
    layer_a_sample,
    roll_diagnostic,
)


def test_frozen_inputs_have_201_exact_steps_and_shared_t0() -> None:
    a1 = [layer_a_sample(LAYER_A1_GRAVITY_CONSISTENT, i) for i in range(201)]
    a2 = [layer_a_sample(LAYER_A2_BODY_Z_DIRECTION, i) for i in range(201)]
    assert len(a1) == len(a2) == 201
    assert a1[0].measurement.time_s == 0.0
    assert a1[-1].measurement.time_s == 2.0
    for i, (left, right) in enumerate(zip(a1, a2, strict=True)):
        assert left.measurement.time_s == right.measurement.time_s == DT_S * i
        np.testing.assert_array_equal(
            left.measurement.angular_velocity_body_radps,
            right.measurement.angular_velocity_body_radps,
        )
        np.testing.assert_allclose(
            np.linalg.norm(left.measurement.specific_force_body_mps2),
            np.linalg.norm(right.measurement.specific_force_body_mps2),
            atol=1e-14, rtol=0,
        )
        np.testing.assert_array_equal(
            right.measurement.specific_force_body_mps2, [0.0, 0.0, GRAVITY_MPS2]
        )
    np.testing.assert_array_equal(
        a1[0].measurement.specific_force_body_mps2,
        a2[0].measurement.specific_force_body_mps2,
    )


@pytest.mark.parametrize("index", [0, 25, 100, 200])
def test_a1_uses_truth_only_to_construct_specific_force(index: int) -> None:
    sample = layer_a_sample(LAYER_A1_GRAVITY_CONSISTENT, index)
    expected = GRAVITY_MPS2 * rotate_world_to_body(
        sample.truth_q_wb, np.array([0.0, 0.0, 1.0])
    )
    np.testing.assert_array_equal(sample.measurement.specific_force_body_mps2, expected)
    with pytest.raises(ValueError):
        sample.truth_q_wb.setflags(write=True)
    assert "truth" not in signature(MinimalAttitudeEstimator.initialize).parameters
    assert "truth" not in signature(MinimalAttitudeEstimator.update).parameters


def test_descriptor_identity_is_deterministic_and_case_specific() -> None:
    first = LayerADescriptor(LAYER_A1_GRAVITY_CONSISTENT)
    assert first == LayerADescriptor(LAYER_A1_GRAVITY_CONSISTENT)
    assert first.input_sha256 == LayerADescriptor(LAYER_A1_GRAVITY_CONSISTENT).input_sha256
    assert first.input_sha256 != LayerADescriptor(LAYER_A2_BODY_Z_DIRECTION).input_sha256
    with pytest.raises(ValueError, match="timing"):
        replace(first, dt_s=0.02)
    with pytest.raises(ValueError, match="identity"):
        replace(first, angular_rate_body_radps=(0.3, 0.0, 0.0))


def _synthetic_snapshot() -> AttitudeEstimatorDiagnosticSnapshot:
    q_pred = quaternion_from_euler_zyx(0.1, 0.0, 0.0)
    measured = np.array([0.0, 0.0, 1.0])
    predicted = rotate_world_to_body(q_pred, measured)
    residual = np.cross(measured, predicted)
    fraction = CORRECTION_GAIN_S * DT_S
    delta = np.concatenate(([1.0], 0.5 * fraction * residual))
    delta /= np.linalg.norm(delta)
    return AttitudeEstimatorDiagnosticSnapshot(
        timestamp=DT_S,
        sample_index=None,
        event_kind="UPDATE",
        specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY_MPS2]),
        angular_velocity_body_radps=np.array([0.2, 0.0, 0.0]),
        specific_force_norm=GRAVITY_MPS2,
        correction_gate_pass=True,
        gate_reason="APPLIED",
        dt_s=DT_S,
        corrected_gyro_body_radps=np.array([0.2, 0.0, 0.0]),
        q_pred_wb=q_pred,
        predicted_up_body=predicted,
        measured_specific_force_direction_body=measured,
        alignment_error_body=residual,
        correction_fraction=fraction,
        delta_q_body=delta,
        q_after_correction_wb=q_pred,
    )


def test_formula_checker_accepts_handmade_snapshot_and_rejects_mismatch() -> None:
    snapshot = _synthetic_snapshot()
    assert check_update_formula(snapshot)
    assert not check_update_formula(replace(snapshot, alignment_error_body=np.zeros(3)))
    assert snapshot.delta_q_body is not None
    assert check_update_formula(replace(snapshot, delta_q_body=-snapshot.delta_q_body))


def test_roll_applicability_rejects_nonroll_and_unwrap_ambiguity() -> None:
    snapshot = _synthetic_snapshot()
    truth = quaternion_from_euler_zyx(0.1, 0.0, 0.0)
    result = roll_diagnostic(truth, snapshot)
    assert result != ROLL_BUDGET_NOT_APPLICABLE
    assert (
        roll_diagnostic(quaternion_from_euler_zyx(0.1, 2e-6, 0), snapshot)
        == ROLL_BUDGET_NOT_APPLICABLE
    )
    assert (
        roll_diagnostic(quaternion_from_euler_zyx(0.1, 0, 2e-6), snapshot)
        == ROLL_BUDGET_NOT_APPLICABLE
    )
    assert (
        roll_diagnostic(truth, snapshot, previous_rolls=(-3.1, 0.1, 0.1))
        == ROLL_BUDGET_NOT_APPLICABLE
    )


def test_predeclared_rule_evaluator_has_fixed_terminal_gap() -> None:
    inputs = LayerACriterionInputs(
        initialization_identical=True,
        gyro_identical=True,
        force_norm_identical=True,
        timestamps_identical=True,
        estimator_parameters_identical=True,
        a2_formula_consistent=True,
        a2_roll_correction_increments_rad=(-0.001,) * 200,
        a1_terminal_attitude_error_rad=0.001,
        a2_terminal_attitude_error_rad=0.02,
    )
    assert evaluate_layer_a_criteria(inputs)
    assert not evaluate_layer_a_criteria(replace(inputs, a2_terminal_attitude_error_rad=0.005))
    assert not evaluate_layer_a_criteria(
        replace(inputs, a2_roll_correction_increments_rad=(0.001,) + (-0.001,) * 199)
    )
