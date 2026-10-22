"""Dynamic scene identity selection must follow each original CSV record."""

import csv
import hashlib
import json

import pytest

from visualization.replay import load_replay


def test_dynamic_scenes_select_per_record_and_reject_mutation(tmp_path):
    raw = []
    for revision in (0, 1):
        value = json.dumps(
            {"schema": "quadcontrol.world.v1", "map_revision": revision}, sort_keys=True
        )
        raw.append((value, hashlib.sha256(value.encode()).hexdigest()))
    scene_path = tmp_path / "scenes.jsonl"
    scene_path.write_text(
        "".join(json.dumps({"sha256": digest, "json": value}) + "\n" for value, digest in raw)
    )
    path = tmp_path / "trajectory.csv"
    with path.open("w", newline="") as stream:
        fields = [
            "step_index",
            "state_time_s",
            *[f"position_{a}_world_m" for a in "xyz"],
            *[f"velocity_{a}_world_mps" for a in "xyz"],
            *[f"quaternion_{a}" for a in "wxyz"],
            *[f"angular_velocity_{a}_body_radps" for a in "xyz"],
            "observation_source",
            "world_sha256",
        ]
        writer = csv.writer(stream)
        writer.writerow(fields)
        for index, (_, digest) in enumerate(raw):
            writer.writerow(
                [
                    index,
                    (index + 1) * 0.001,
                    0,
                    0,
                    2.5,
                    0,
                    0,
                    0,
                    1,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    "ESTIMATED",
                    digest,
                ]
            )
    source = load_replay(path)
    assert [s.world_json for s in source.samples] == [value for value, _ in raw]
    scene_path.write_text(scene_path.read_text().replace("map_revision", "changed_field"))
    with pytest.raises(ValueError, match="hash mismatch"):
        load_replay(path)
