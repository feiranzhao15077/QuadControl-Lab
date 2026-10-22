"""Exclusive development-run artifacts, including the actual uncommitted source closure."""

from __future__ import annotations

import csv
import hashlib
import importlib.metadata
import json
import platform
import subprocess
import zipfile
from pathlib import Path
from typing import Any

from visualization.protocol import PoseSample


def source_snapshot(root: Path, destination: Path) -> dict[str, Any]:
    files = sorted({p for directory in (
        "core", "controllers", "simulation", "estimation", "experiments", "visualization",
        "navigation", "configs", "tools", "unity/QuadControlViewer/Assets",
        "unity/QuadControlViewer/ProjectSettings",
        "unity/QuadControlViewer/Packages",
    ) for p in (root / directory).rglob("*")
        if p.is_file() and (directory.startswith("unity/") or p.suffix in {
            ".py", ".yaml", ".json", ".cs", ".uxml", ".uss", ".tss", ".txt", ".ps1",
        })} | {root / "pyproject.toml"} | set(root.glob("requirements-autonomy*.txt")))
    hashes = {}
    with zipfile.ZipFile(destination, "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in files:
            relative = path.relative_to(root).as_posix()
            data = path.read_bytes()
            hashes[relative] = hashlib.sha256(data).hexdigest()
            archive.writestr(relative, data)
    return {
        "base_commit": subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=root, text=True,
        ).strip(),
        "dirty_status": subprocess.check_output(
            ["git", "status", "--porcelain"], cwd=root, text=True,
        ).splitlines(),
        "source_sha256": hashes,
        "python": platform.python_version(), "platform": platform.platform(),
        "packages": {p: importlib.metadata.version(p) for p in ("numpy", "PyYAML")},
    }


class RunJournal:
    def __init__(self, *, root: Path, output_root: Path, run_id: str, mode: str) -> None:
        self.path = output_root / run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.manifest: dict[str, Any] = {
            "schema": "quadcontrol.autonomy.development.v1", "run_id": run_id,
            "experiment_kind": "VISUALIZATION_DEVELOPMENT", "mode": mode,
            "status": "RUNNING", "source": source_snapshot(root, self.path / "source.zip"),
        }
        self._stream = (self.path / "samples.csv").open("x", encoding="utf-8", newline="")
        self._writer = csv.writer(self._stream)
        self._writer.writerow([
            "state_index", "sim_time_s", "position_valid", "velocity_valid",
            "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz",
            "wx", "wy", "wz", "observation_source", "attitude_source",
        ])
        self._events = (self.path / "events.jsonl").open("x", encoding="utf-8")
        self.count = 0
        self._save_manifest()

    def sample(self, sample: PoseSample) -> None:
        self._writer.writerow([
            sample.state_index, sample.sim_time_s,
            bool(sample.position_enu_m), bool(sample.velocity_enu_mps),
            *(sample.position_enu_m or ("", "", "")),
            *(sample.velocity_enu_mps or ("", "", "")),
            *sample.attitude_wxyz, *sample.angular_velocity_flu_radps,
            sample.observation_source, sample.attitude_source,
        ])
        self.count += 1

    def event(self, event: dict[str, Any]) -> None:
        self._events.write(json.dumps(event, allow_nan=False) + "\n")
        self._events.flush()

    def finish(self, status: str, reason: str = "") -> None:
        self._stream.close()
        self._events.close()
        self.manifest.update(status=status, reason=reason, sample_count=self.count)
        self.manifest["samples_sha256"] = hashlib.sha256(
            (self.path / "samples.csv").read_bytes(),
        ).hexdigest()
        self._save_manifest()

    def _save_manifest(self) -> None:
        # Only this newly-created run owns this manifest. Never reuse an old run id.
        (self.path / "manifest.json").write_text(
            json.dumps(self.manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8",
        )
