"""Gate A compares frozen code with OFF; Gate B compares instrumented OFF/ON."""

from __future__ import annotations

import io
import json
import os
import subprocess
import sys
import tarfile
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest

pytestmark = pytest.mark.physics

BASELINE_COMMIT = "cf13a880b1a94fefc6483f9084baf0cda9e85301"
ROOT = Path(__file__).resolve().parents[2]
PROBE = (ROOT / "tests/fixtures/diagnostic_gate_probe.py").read_text(encoding="utf-8")


def _signature(root: Path, mode: str) -> dict[str, object]:
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(root)
    finished = subprocess.run(
        [sys.executable, "-c", PROBE, mode],
        cwd=root,
        env=environment,
        check=True,
        capture_output=True,
        text=True,
    )
    return json.loads(finished.stdout)


def test_gate_a_frozen_baseline_equals_instrumented_off() -> None:
    supplied = os.environ.get("QUADCONTROL_FROZEN_BASELINE_ROOT")
    if supplied is not None:
        baseline = Path(supplied)
        assert subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=baseline, check=True,
            capture_output=True, text=True,
        ).stdout.strip() == BASELINE_COMMIT
        assert not subprocess.run(
            ["git", "status", "--porcelain", "--untracked-files=all"], cwd=baseline,
            check=True, capture_output=True, text=True,
        ).stdout
        frozen = _signature(baseline, "off")
    else:
        archive = subprocess.run(
            ["git", "archive", "--format=tar", BASELINE_COMMIT], cwd=ROOT,
            check=True, capture_output=True,
        ).stdout
        with TemporaryDirectory(prefix="quadcontrol-frozen-gate-") as directory:
            baseline = Path(directory)
            with tarfile.open(fileobj=io.BytesIO(archive), mode="r:") as bundle:
                bundle.extractall(path=baseline, filter="data")
            frozen = _signature(baseline, "off")
    current = _signature(ROOT, "off")
    assert frozen == current
    assert current["counts"] == {
        "sensor": 4, "acceleration": 4, "initialize": 1, "update": 3, "controller": 4,
    }


def test_gate_b_instrumented_off_equals_on() -> None:
    off = _signature(ROOT, "off")
    on = _signature(ROOT, "on")
    assert off == on
