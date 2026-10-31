"""Adapters for existing artifacts. Formal paired files contain NO position trace."""

from __future__ import annotations

import csv
import hashlib
import json
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

from visualization.heading_monitor import MonitorTimeline, load_monitor_timeline
from visualization.protocol import PoseSample


@dataclass(frozen=True, slots=True)
class ReplaySource:
    path: Path
    sha256: str
    samples: tuple[PoseSample, ...]
    monitor: MonitorTimeline | None = None
    monitor_sha256: str = ""


def load_scenes(directory: Path) -> dict[str, str]:
    scenes = {}
    path = directory / "scenes.jsonl"
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            row = json.loads(line)
            raw = row["json"]
            if hashlib.sha256(raw.encode()).hexdigest() != row["sha256"]:
                raise ValueError("Dynamic scene hash mismatch")
            if row["sha256"] in scenes and scenes[row["sha256"]] != raw:
                raise ValueError("Conflicting scene identity")
            scenes[row["sha256"]] = raw
    else:
        path = directory / "world.json"
        if path.exists():
            raw = path.read_text(encoding="utf-8")
            scenes[hashlib.sha256(raw.encode()).hexdigest()] = raw
    return scenes


def load_replay(path: Path) -> ReplaySource:
    raw = path.read_bytes()
    scenes = load_scenes(path.parent)
    if path.suffix.lower() == ".csv":
        rows = csv.DictReader(raw.decode("utf-8-sig").splitlines())
        samples = tuple(
            PoseSample(
                state_index=int(row["step_index"]) + 1,
                sim_time_s=float(row["state_time_s"]),
                position_enu_m=tuple(float(row[f"position_{a}_world_m"]) for a in "xyz"),
                velocity_enu_mps=tuple(float(row[f"velocity_{a}_world_mps"]) for a in "xyz"),
                attitude_wxyz=tuple(float(row[f"quaternion_{a}"]) for a in "wxyz"),
                angular_velocity_flu_radps=tuple(
                    float(row[f"angular_velocity_{a}_body_radps"]) for a in "xyz"
                ),
                observation_source=row["observation_source"],
                scenario_id=row.get("scenario_id", ""),
                mission_state=row.get("mission_state", ""),
                reference_enu_m=tuple(float(row[f"reference_position_{a}_world_m"]) for a in "xyz")
                if row.get("scenario_id")
                else (),
                world_json=scenes[row["world_sha256"]] if row.get("world_sha256") else "",
                world_sha256=row.get("world_sha256", ""),
            )
            for row in rows
        )
    elif path.suffix.lower() == ".json":
        artifact = json.loads(raw)
        samples = tuple(
            PoseSample(
                state_index=row["state_index"],
                sim_time_s=row["timestamp"],
                position_enu_m=(),
                velocity_enu_mps=(),
                attitude_wxyz=tuple(row["attitude_truth"]),
                angular_velocity_flu_radps=tuple(row["angular_velocity_truth"]),
                observation_source=row["source_mode"],
            )
            for row in artifact["trajectory"]
        )
    else:
        raise ValueError("source must be a baseline CSV or formal paired JSON")
    if not samples:
        raise ValueError("artifact has no samples")
    for previous, current in pairwise(samples):
        if current.state_index <= previous.state_index or current.sim_time_s <= previous.sim_time_s:
            raise ValueError("artifact indices and committed timestamps must increase")
    monitor, monitor_hash = load_monitor_timeline(path.parent)
    return ReplaySource(
        path.resolve(), hashlib.sha256(raw).hexdigest(), samples, monitor, monitor_hash,
    )


def display_samples(source: ReplaySource, rate_hz: float = 50.0) -> tuple[PoseSample, ...]:
    """Select original samples for display; never interpolate or alter source data."""
    if rate_hz <= 0:
        raise ValueError("display rate must be positive")
    selected = []
    next_time = source.samples[0].sim_time_s
    for sample in source.samples:
        if sample.sim_time_s + 1e-12 >= next_time:
            selected.append(sample)
            next_time = sample.sim_time_s + 1.0 / rate_hz
    if selected[-1] is not source.samples[-1]:
        selected.append(source.samples[-1])
    return tuple(selected)


def export_replay(source: ReplaySource, destination: Path, *, rate_hz: float = 50.0) -> int:
    destination.parent.mkdir(parents=True, exist_ok=True)
    samples = display_samples(source, rate_hz)
    # Exclusive creation protects existing exports and all historical artifacts.
    with destination.open("x", encoding="utf-8", newline="\n") as stream:
        for sequence, sample in enumerate(samples):
            message = sample.frame(
                run_id=f"replay-{source.sha256[:16]}",
                sequence=sequence,
                source_sha256=source.sha256,
                source_label=source.path.name,
                playback_state="RECORDED",
            )
            if source.monitor is not None:
                message["heading_monitor"] = source.monitor.at(sample.sim_time_s)
                message["heading_monitor_valid"] = message["heading_monitor"] is not None
            stream.write(json.dumps(message, allow_nan=False, separators=(",", ":")) + "\n")
    return len(samples)
