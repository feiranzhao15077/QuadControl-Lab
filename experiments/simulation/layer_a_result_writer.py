"""Atomic, log-only publisher for versioned Layer A controlled-input records."""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
from pathlib import Path
from typing import Any

from experiments.simulation.layer_a_result_schema import (
    A1,
    A2,
    ARTIFACT_FILES,
    CASE_FILES,
    LayerAResultSchemaError,
    canonical_json_bytes,
    validate_layer_a_result,
)


def _sha256(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def _manifest(record: dict[str, Any], hashes: dict[str, str]) -> dict[str, Any]:
    return {
        key: record[key]
        for key in (
            "schema_version",
            "experiment_type",
            "experiment_id",
            "created_by_commit",
            "harness_commit",
            "instrumentation_commit",
            "instrumentation_source_sha256",
            "environment_fingerprint",
            "estimator_configuration",
            "criterion_identity",
            "parent_protocol_identity",
            "descriptors",
        )
    } | {"artifact_sha256": hashes, "artifact_files": list(ARTIFACT_FILES)}


def _read_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise LayerAResultSchemaError(f"invalid Layer A artifact: {path.name}") from error


def validate_published_layer_a(directory: Path) -> dict[str, Any]:
    """Verify exact files, canonical bytes, hashes, and reconstructed full schema."""
    expected = {"manifest.json", *ARTIFACT_FILES}
    if not directory.is_dir() or {path.name for path in directory.iterdir()} != expected:
        raise LayerAResultSchemaError("Layer A artifact file set is incomplete or unexpected")
    manifest = _read_json(directory / "manifest.json")
    if type(manifest) is not dict:
        raise LayerAResultSchemaError("manifest must be an object")
    hashes = manifest.get("artifact_sha256")
    if (
        type(hashes) is not dict
        or set(hashes) != set(ARTIFACT_FILES)
        or manifest.get("artifact_files") != list(ARTIFACT_FILES)
    ):
        raise LayerAResultSchemaError("manifest artifact inventory is invalid")
    payloads: dict[str, Any] = {}
    for name in ARTIFACT_FILES:
        data = (directory / name).read_bytes()
        payloads[name] = _read_json(directory / name)
        if _sha256(data) != hashes[name] or data != canonical_json_bytes(payloads[name]):
            raise LayerAResultSchemaError(f"artifact hash or canonical encoding mismatch: {name}")
    if (directory / "manifest.json").read_bytes() != canonical_json_bytes(manifest):
        raise LayerAResultSchemaError("manifest is not canonically encoded")
    record = {
        key: value
        for key, value in manifest.items()
        if key not in ("artifact_sha256", "artifact_files")
    }
    record["cases"] = {A1: payloads[CASE_FILES[A1]], A2: payloads[CASE_FILES[A2]]}
    record["analysis"] = payloads["analysis.json"]
    validate_layer_a_result(record)
    if _manifest(record, hashes) != manifest:
        raise LayerAResultSchemaError("manifest identity does not match reconstructed result")
    return record


class LayerAResultWriter:
    """Consume a completed record; never import or run estimator, IMU, or plant."""

    def __init__(self, root: Path) -> None:
        self._root = Path(root).resolve()
        source_root = Path(__file__).resolve().parents[2]
        if self._root == source_root or self._root.is_relative_to(source_root):
            raise ValueError("Layer A results must be outside the source checkout")

    def publish(self, completed_record: dict[str, Any]) -> Path:
        # Own the submitted JSON value before validation/publication. Caller mutation
        # cannot change one artifact after another has been encoded.
        record = json.loads(canonical_json_bytes(completed_record))
        validate_layer_a_result(record)
        payloads = {
            CASE_FILES[A1]: canonical_json_bytes(record["cases"][A1]),
            CASE_FILES[A2]: canonical_json_bytes(record["cases"][A2]),
            "analysis.json": canonical_json_bytes(record["analysis"]),
        }
        hashes = {name: _sha256(data) for name, data in payloads.items()}
        manifest = _manifest(record, hashes)
        encoded_manifest = canonical_json_bytes(manifest)
        self._root.mkdir(parents=True, exist_ok=True)
        destination = self._root / record["experiment_id"]
        if destination.exists():
            raise FileExistsError(f"Layer A result already exists: {destination}")
        temporary = Path(tempfile.mkdtemp(prefix=".layer-a-", dir=self._root))
        try:
            for name, data in payloads.items():
                self._write(temporary / name, data)
            self._write(temporary / "manifest.json", encoded_manifest)
            validate_published_layer_a(temporary)
            if destination.exists():
                raise FileExistsError(f"Layer A result already exists: {destination}")
            os.rename(temporary, destination)
        except Exception:
            for name in (*ARTIFACT_FILES, "manifest.json"):
                (temporary / name).unlink(missing_ok=True)
            temporary.rmdir()
            raise
        return destination

    @staticmethod
    def _write(path: Path, payload: bytes) -> None:
        with path.open("xb") as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
