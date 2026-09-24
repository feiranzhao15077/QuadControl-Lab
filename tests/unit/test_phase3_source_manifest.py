"""Release source-manifest guards; no formal simulation is executed."""

from __future__ import annotations

import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from experiments.simulation import formal_run_preflight as preflight_module

pytestmark = pytest.mark.unit

_REPOSITORY = Path(__file__).resolve().parents[2]
_MANIFEST = _REPOSITORY / "docs/experiments/release_candidate_file_manifest.md"
_REQUIRED_RUNTIME = frozenset(
    {
        "experiments/simulation/environment_fingerprint.py",
        "experiments/simulation/estimated_attitude_loop.py",
        "experiments/simulation/formal_estimator_preflight.py",
        "experiments/simulation/formal_result_schema.py",
        "experiments/simulation/formal_run_preflight.py",
        "experiments/simulation/paired_configuration.py",
        "experiments/simulation/paired_logging.py",
        "experiments/simulation/paired_protocol.py",
        "experiments/simulation/paired_run_descriptor.py",
        "experiments/simulation/paired_runner.py",
        "simulation/runner/sensor_context.py",
    }
)


def _manifest_rows() -> dict[str, str]:
    assert _MANIFEST.is_file()
    text = _MANIFEST.read_text(encoding="utf-8")
    rows = re.findall(r"^\| `([^`]+)` \| ([ABCD]) \|", text, flags=re.MULTILINE)
    assert len(rows) == len({path for path, _category in rows})
    return dict(rows)


def test_manifest_exists_and_covers_required_source_paths() -> None:
    rows = _manifest_rows()
    assert {path for path, category in rows.items() if category == "A"} == _REQUIRED_RUNTIME
    assert len(rows) == 35  # 31 audited files plus four later audit files.
    assert all((_REPOSITORY / path).is_file() for path in rows)
    assert not any("__pycache__" in path or path.endswith(".pyc") for path in rows)


def test_ignored_runtime_python_source_is_rejected(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    ignored = tmp_path / "experiments/simulation/ignored.py"
    ignored.parent.mkdir(parents=True)
    ignored.write_text("", encoding="utf-8")
    (tmp_path / ".gitignore").write_text("ignored.py\n", encoding="utf-8")
    monkeypatch.setattr(preflight_module, "_REPOSITORY", tmp_path)
    monkeypatch.setattr(
        preflight_module.subprocess, "run",
        lambda *_args, **_kwargs: SimpleNamespace(stdout=b""),
    )
    assert preflight_module._sources_absent_from_git() == (
        "experiments/simulation/ignored.py",
    )
