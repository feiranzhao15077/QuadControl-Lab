"""Post-fit classification has explicit information and completeness gates."""

import json

import pytest

from navigation.heading_calibration_validation import classify_offset
from tools.accept_heading_calibration_validation import SPEC


@pytest.mark.parametrize(
    "bias,expected",
    [(0.003, "POSITIVE_OFFSET"), (-0.003, "NEGATIVE_OFFSET"), (0.0, "ZERO_COMPATIBLE")],
)
def test_signed_zero_classification(bias, expected):
    fit = {
        "status": "SUFFICIENT_LOCAL_INFORMATION",
        "bias_rad": bias,
        "local_95_halfwidth_rad": 0.001,
    }
    assert classify_offset(fit, complete=True) == expected


def test_incomplete_or_information_poor_record_cannot_classify_bias():
    fit = {
        "status": "SUFFICIENT_LOCAL_INFORMATION",
        "bias_rad": 0.1,
        "local_95_halfwidth_rad": 0.001,
    }
    assert classify_offset(fit, complete=False) == "INCOMPLETE_RECORD"
    fit["status"] = "INSUFFICIENT_INFORMATION"
    assert classify_offset(fit, complete=True) == "INSUFFICIENT_INFORMATION"


def test_interval_touching_zero_remains_zero_compatible():
    for center in (-0.001, 0.001):
        fit = {
            "status": "SUFFICIENT_LOCAL_INFORMATION",
            "bias_rad": center,
            "local_95_halfwidth_rad": 0.001,
        }
        assert classify_offset(fit, complete=True) == "ZERO_COMPATIBLE"


def test_frozen_seeds_disjoint_from_pilot_and_each_other():
    spec = json.loads(SPEC.read_text())
    seeds = [task[key] for task in spec["tasks"] for key in ("noise_seed", "heading_seed")]
    assert len(seeds) == len(set(seeds)) == 6
    assert not set(seeds) & {20261030101, 20261030102}
    assert {task["bias_rad"] for task in spec["tasks"]} == {-0.003, 0.0, 0.003}
    assert spec["physical_design"]["cycles"] == 48
