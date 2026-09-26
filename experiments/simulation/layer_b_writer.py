"""Atomic, consumer-only persistence for a complete Layer B record."""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
from pathlib import Path
from typing import Any

from experiments.simulation.layer_b_identity import canonical_bytes
from experiments.simulation.layer_b_schema import validate_layer_b_result

DATA_FILES = ("replay.json", "diagnostics.json", "analysis.json")
MANIFEST_FIELDS = (
    "schema_version", "experiment_id", "execution_commit", "protocol_commit",
    "instrumentation_commit", "diagnostic_schema_version", "parent_experiment_id",
    "parent_protocol_commit", "parent_config_hash", "parent_environment_fingerprint",
    "parent_manifest_sha256", "parent_ideal_sha256", "parent_estimated_sha256",
    "environment_fingerprint", "criterion_identity", "final_status",
)


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def validate_published_layer_b(directory: Path) -> dict[str, Any]:
    root = Path(directory)
    if not root.is_dir() or {path.name for path in root.iterdir()} != {
        "manifest.json", *DATA_FILES,
    }:
        raise ValueError("Layer B artifact file set incomplete")
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    hashes = manifest.get("artifact_sha256")
    if type(hashes) is not dict or set(hashes) != set(DATA_FILES):
        raise ValueError("Layer B artifact hashes incomplete")
    if (root / "manifest.json").read_bytes() != canonical_bytes(manifest):
        raise ValueError("Layer B manifest is not canonical")
    data = {}
    for name in DATA_FILES:
        raw = (root / name).read_bytes()
        value = json.loads(raw)
        if _sha(raw) != hashes[name] or raw != canonical_bytes(value):
            raise ValueError(f"Layer B artifact hash/encoding mismatch: {name}")
        data[name] = value
    analysis = data["analysis.json"]
    record = {key: manifest[key] for key in MANIFEST_FIELDS}
    record.update({
        "replay_shared_record": data["replay.json"],
        "diagnostic_events": data["diagnostics.json"],
        "replay_equivalence": analysis["replay_equivalence"],
        "formula_audit": analysis["formula_audit"],
        "event_integrity": analysis["event_integrity"],
        "B1_result": analysis["B1_result"],
        "B2_result": analysis["B2_result"],
        "B3_result": analysis["B3_result"],
    })
    return validate_layer_b_result(record)


class LayerBResultWriter:
    """No dependency on estimator, simulation, or analysis implementation."""

    def __init__(self, output_root: Path) -> None:
        self.root = Path(output_root).resolve()
        source = Path(__file__).resolve().parents[2]
        if self.root == source or self.root.is_relative_to(source):
            raise ValueError("Layer B artifact must be outside source checkout")

    def publish(self, completed_record: dict[str, Any]) -> Path:
        record = json.loads(canonical_bytes(completed_record))
        validate_layer_b_result(record)
        destination = self.root / record["experiment_id"]
        if destination.exists():
            raise FileExistsError("Layer B experiment destination already exists")
        payloads = {
            "replay.json": canonical_bytes(record["replay_shared_record"]),
            "diagnostics.json": canonical_bytes(record["diagnostic_events"]),
            "analysis.json": canonical_bytes({key: record[key] for key in (
                "replay_equivalence", "formula_audit", "event_integrity",
                "B1_result", "B2_result", "B3_result",
            )}),
        }
        manifest = {key: record[key] for key in MANIFEST_FIELDS}
        manifest["artifact_sha256"] = {key: _sha(data) for key, data in payloads.items()}
        payloads["manifest.json"] = canonical_bytes(manifest)
        self.root.mkdir(parents=True, exist_ok=True)
        temporary = Path(tempfile.mkdtemp(prefix=".layer-b-", dir=self.root))
        try:
            for name, content in payloads.items():
                with (temporary / name).open("xb") as stream:
                    stream.write(content)
                    stream.flush()
                    os.fsync(stream.fileno())
            validate_published_layer_b(temporary)
            if destination.exists():
                raise FileExistsError("Layer B experiment destination already exists")
            os.rename(temporary, destination)
        except Exception:
            for name in payloads:
                (temporary / name).unlink(missing_ok=True)
            temporary.rmdir()
            raise
        return destination
