"""An unallocatable request terminates and preserves its physical context."""

import json

import numpy as np
import pytest

from core.mixer import AllocationFailure, AllocationFailureReason
from navigation import benchmark


def test_allocation_failure_is_recorded_without_a_fabricated_rotor_command(tmp_path, monkeypatch):
    reason = next(iter(AllocationFailureReason))

    def fail(*, requested_wrench, params):
        return AllocationFailure(
            requested_wrench=requested_wrench,
            raw_allocation_n0=np.array([-1.0, 0.0, 0.0, 0.0]),
            violation_index=(0,),
            failure_reason=reason,
        )

    monkeypatch.setattr(benchmark, "allocate", fail)
    with pytest.raises(RuntimeError, match="Allocation failure"):
        benchmark.run_scenario("hover_offset", output_root=tmp_path, duration_override=0.01)
    manifest_path = next(tmp_path.glob("*/manifest.json"))
    manifest = json.loads(manifest_path.read_text())
    assert manifest["status"] == "FAILED" and manifest["sample_count"] == 0
    event = json.loads((manifest_path.parent / "events.jsonl").read_text())
    assert event["failure_reason"] == reason.value
    assert event["source"] == "IDEAL_BENCHMARK"
    assert event["step_index"] == 0 and event["raw_allocation"][0] < 0
    assert (manifest_path.parent / "controls.jsonl").read_text() == ""
