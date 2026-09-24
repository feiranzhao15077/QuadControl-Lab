"""Read-only runtime environment identity for a future formal paired experiment."""

from __future__ import annotations

import hashlib
import json
import platform
from dataclasses import dataclass
from importlib import metadata

__all__ = ["EnvironmentFingerprint", "capture_environment_fingerprint"]


@dataclass(frozen=True, slots=True)
class EnvironmentFingerprint:
    """Interpreter, host platform, and pinned runtime dependency versions."""

    python_version: str
    platform: str
    dependencies: tuple[tuple[str, str | None], ...]

    def __post_init__(self) -> None:
        if not self.python_version or not self.platform:
            raise ValueError("environment fingerprint requires Python and platform")
        names = tuple(name for name, _version in self.dependencies)
        if names != ("numpy", "PyYAML", "scipy"):
            raise ValueError("environment fingerprint requires numpy, PyYAML, scipy")
        if any(not version for _name, version in self.dependencies[:2]):
            raise ValueError("required dependency version is missing")

    @property
    def sha256(self) -> str:
        payload = json.dumps(
            {
                "python_version": self.python_version,
                "platform": self.platform,
                "dependencies": self.dependencies,
            },
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        return hashlib.sha256(payload).hexdigest()


def capture_environment_fingerprint() -> EnvironmentFingerprint:
    """Capture installed versions without importing dependencies or advancing a run."""
    versions: list[tuple[str, str | None]] = []
    for name in ("numpy", "PyYAML", "scipy"):
        try:
            version = metadata.version(name)
        except metadata.PackageNotFoundError:
            version = None
        versions.append((name, version))
    return EnvironmentFingerprint(
        python_version=platform.python_version(),
        platform=platform.platform(),
        dependencies=tuple(versions),
    )
