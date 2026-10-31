"""Versioned display frames. Invalid fields stay absent, never fabricated estimates."""

from __future__ import annotations

import hashlib
import json
import math
import struct
from dataclasses import asdict, dataclass
from functools import lru_cache
from typing import Any

SCHEMA = "quadcontrol.viewer.v1"
MAX_PACKET_BYTES = 65536


def _check_world(raw: str, digest: str) -> None:
    if hashlib.sha256(raw.encode()).hexdigest() != digest:
        raise ValueError("World scene hash mismatch")
    if json.loads(raw).get("schema") != "quadcontrol.world.v1":
        raise ValueError("Unknown world scene schema")


@lru_cache(maxsize=4)
def _check_small_world(raw: str, digest: str) -> None:
    # Keys contain immutable JSON and the claimed digest, never just a digest.
    _check_world(raw, digest)


def _vector(value: object, size: int, name: str) -> tuple[float, ...]:
    if not isinstance(value, (tuple, list)) or len(value) not in (0, size):
        raise ValueError(f"{name} must be absent or have {size} components")
    result = tuple(float(x) for x in value)
    if not all(math.isfinite(x) for x in result):
        raise ValueError(f"{name} contains a non-finite value")
    return result


@dataclass(frozen=True, slots=True)
class PoseSample:
    """One recorded/committed state, always using native ENU/FLU and wxyz."""

    state_index: int
    sim_time_s: float
    position_enu_m: tuple[float, ...]
    velocity_enu_mps: tuple[float, ...]
    attitude_wxyz: tuple[float, ...]
    angular_velocity_flu_radps: tuple[float, ...]
    observation_source: str
    attitude_source: str = "PLANT_TRUTH"
    scenario_id: str = ""
    mission_state: str = ""
    reference_enu_m: tuple[float, ...] = ()
    world_json: str = ""
    world_sha256: str = ""

    def __post_init__(self) -> None:
        if type(self.state_index) is not int or self.state_index < 0:
            raise ValueError("state_index must be a non-negative integer")
        if not math.isfinite(self.sim_time_s) or self.sim_time_s < 0:
            raise ValueError("simulation time must be finite and non-negative")
        for name, size in (("position_enu_m", 3), ("velocity_enu_mps", 3),
                           ("attitude_wxyz", 4), ("angular_velocity_flu_radps", 3)):
            object.__setattr__(self, name, _vector(getattr(self, name), size, name))
        if len(self.attitude_wxyz) != 4:
            raise ValueError("display sample requires an explicit attitude")
        norm = math.sqrt(sum(x * x for x in self.attitude_wxyz))
        if abs(norm - 1.0) > 1e-6:
            raise ValueError("attitude must be a unit quaternion; reject, do not repair")
        if not self.observation_source or not self.attitude_source:
            raise ValueError("sources must be explicit")
        object.__setattr__(
            self, "reference_enu_m", _vector(self.reference_enu_m, 3, "reference_enu_m"),
        )
        if self.scenario_id and (len(self.reference_enu_m) != 3 or self.mission_state not in {
            "READY", "TAKEOFF", "HOVER", "NAVIGATE", "REPLAN", "LAND", "COMPLETED", "FAILED",
        }):
            raise ValueError("navigation display requires an explicit reference and mission state")
        if self.world_json or self.world_sha256:
            if type(self.world_json) is str and type(self.world_sha256) is str \
                    and len(self.world_json) <= MAX_PACKET_BYTES:
                _check_small_world(self.world_json, self.world_sha256)
            else:
                _check_world(self.world_json, self.world_sha256)

    def frame(
        self, *, run_id: str, sequence: int, source_sha256: str,
        source_label: str, playback_state: str = "RUNNING", **extra: Any,
    ) -> dict[str, Any]:
        return {
            "schema": SCHEMA, "kind": "state", "run_id": run_id,
            "sequence": sequence, "source_sha256": source_sha256,
            "source_label": source_label, "playback_state": playback_state,
            "position_valid": bool(self.position_enu_m),
            "velocity_valid": bool(self.velocity_enu_mps),
            **asdict(self), **extra,
        }


def encode_packet(message: dict[str, Any]) -> bytes:
    payload = json.dumps(message, allow_nan=False, separators=(",", ":")).encode("utf-8")
    if not 0 < len(payload) <= MAX_PACKET_BYTES:
        raise ValueError("packet exceeds the display protocol limit")
    return struct.pack("!I", len(payload)) + payload


class PacketDecoder:
    """Incremental TCP framing, including partial headers and coalesced packets."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[dict[str, Any]]:
        self._buffer.extend(data)
        messages = []
        while len(self._buffer) >= 4:
            length = struct.unpack("!I", self._buffer[:4])[0]
            if not 0 < length <= MAX_PACKET_BYTES:
                raise ValueError("invalid packet length")
            if len(self._buffer) < length + 4:
                break
            message = json.loads(self._buffer[4:length + 4])
            del self._buffer[:length + 4]
            if not isinstance(message, dict):
                raise ValueError("packet payload must be an object")
            messages.append(message)
        return messages


def enu_to_unity(position: tuple[float, ...]) -> tuple[float, float, float]:
    x, y, z = position
    return x, z, y


def wxyz_to_unity_xyzw(q: tuple[float, ...]) -> tuple[float, float, float, float]:
    w, x, y, z = q
    return -x, -z, -y, w
