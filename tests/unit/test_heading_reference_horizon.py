"""Reference reconstruction must distinguish a complete prefix from truncation."""

import json

import pytest

from navigation.heading_reference_sensor import SimulatedHeadingReference
from tests.unit.test_heading_shadow import settings
from tools.accept_heading_shadow import audit_reference


def files(tmp_path):
    cfg = settings()["sensor"]
    sensor = SimulatedHeadingReference(cfg)
    rows = []
    csv = ["sim_time_s,qw,qx,qy,qz"]
    for i in range(311):
        t = i * 0.2
        _, r = sensor.sample(t, 0.0)
        rows.append(r)
        csv.append(f"{t},1,0,0,0")
    csv.append("62.105,1,0,0,0")
    (tmp_path / "samples.csv").write_text("\n".join(csv) + "\n")
    (tmp_path / "heading-reference.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    (tmp_path / "manifest.json").write_text(
        json.dumps({"duration_s": 134.5, "estimated_protocol": {"imu_dt_s": 0.005}})
    )
    return cfg, rows


def test_complete_declared_prefix_passes_but_unexplained_truncation_does_not(tmp_path):
    cfg, _ = files(tmp_path)
    assert not audit_reference(tmp_path, cfg)["passed"]
    result = audit_reference(tmp_path, cfg, observation_horizon_s=62.105)
    assert (
        result["passed"]
        and result["reference_samples"] == result["expected_reference_samples"] == 311
    )


@pytest.mark.parametrize("bad", ["lost_final", "corrupt_value"])
def test_declared_horizon_never_accepts_missing_or_modified_measurement(tmp_path, bad):
    cfg, rows = files(tmp_path)
    if bad == "lost_final":
        rows.pop()
    else:
        rows[-1]["heading_rad"] += 0.01
    (tmp_path / "heading-reference.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert not audit_reference(tmp_path, cfg, observation_horizon_s=62.105)["passed"]


@pytest.mark.parametrize("horizon", [-1.0, 135.0, float("nan")])
def test_invalid_reference_horizons_refused(tmp_path, horizon):
    cfg, _ = files(tmp_path)
    with pytest.raises(ValueError):
        audit_reference(tmp_path, cfg, observation_horizon_s=horizon)
