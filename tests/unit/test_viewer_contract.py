"""Display provenance, missing fields, frame conversion and hostile stream boundaries."""

from __future__ import annotations

import json
import socket
import struct
import time
from pathlib import Path

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx, rotation_from_quaternion
from visualization.protocol import (
    MAX_PACKET_BYTES,
    PacketDecoder,
    PoseSample,
    encode_packet,
    enu_to_unity,
    wxyz_to_unity_xyzw,
)
from visualization.replay import export_replay, load_replay
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[2]


def test_reflection_maps_basis_rotations_and_combined_rotation() -> None:
    transform = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]])
    np.testing.assert_array_equal(enu_to_unity((1, 2, 3)), [1, 3, 2])
    for angles in ((0, 0, 0), (np.pi / 2, 0, 0), (-np.pi / 2, 0, 0),
                   (0, np.pi / 2, 0), (0, -np.pi / 2, 0), (0, 0, np.pi / 2),
                   (0, 0, -np.pi / 2), (0.2, -0.4, 1.1)):
        q = quaternion_from_euler_zyx(*angles)
        x, y, z, w = wxyz_to_unity_xyzw(tuple(q))
        actual = rotation_from_quaternion(np.array([w, x, y, z]))
        np.testing.assert_allclose(actual, transform @ rotation_from_quaternion(q) @ transform.T,
                                   atol=1e-14)
        np.testing.assert_allclose(actual, rotation_from_quaternion(np.array([-w, -x, -y, -z])),
                                   atol=1e-14)


def test_framing_handles_partial_and_coalesced_messages_and_rejects_unbounded_length() -> None:
    first = {"kind": "state", "sequence": 1}
    second = {"kind": "ack", "accepted": False}
    data = encode_packet(first) + encode_packet(second)
    decoder = PacketDecoder()
    result = []
    for octet in data:
        result.extend(decoder.feed(bytes([octet])))
    assert result == [first, second]
    assert PacketDecoder().feed(data) == [first, second]
    with pytest.raises(ValueError, match="length"):
        PacketDecoder().feed(struct.pack("!I", MAX_PACKET_BYTES + 1))


def test_real_baseline_export_preserves_original_pose_and_refuses_overwrite(tmp_path) -> None:
    source = load_replay(ROOT / "results/phase6_baseline/attitude_step/timeseries.csv")
    assert len(source.samples) == 10000
    output = tmp_path / "viewer.bytes"
    count = export_replay(source, output)
    frames = [json.loads(line) for line in output.read_text().splitlines()]
    assert count == len(frames) == 501
    indices = {sample.state_index: sample for sample in source.samples}
    for frame in frames:
        original = indices[frame["state_index"]]
        assert frame["sim_time_s"] == original.sim_time_s
        assert frame["position_enu_m"] == list(original.position_enu_m)
        assert frame["attitude_wxyz"] == list(original.attitude_wxyz)
        assert frame["attitude_source"] == "PLANT_TRUTH"
    with pytest.raises(FileExistsError):
        export_replay(source, output)


def test_paired_artifact_never_invents_position_or_uses_estimate_as_body_truth(tmp_path) -> None:
    path = tmp_path / "pair.json"
    path.write_text(json.dumps({"trajectory": [{
        "state_index": 1, "timestamp": 0.001, "source_mode": "ESTIMATED_ATTITUDE_LOOP",
        "attitude_truth": [1, 0, 0, 0], "angular_velocity_truth": [0, 0, 0],
        "attitude": [0, 1, 0, 0],
    }]}))
    sample = load_replay(path).samples[0]
    frame = sample.frame(run_id="run", sequence=1, source_sha256="a" * 64, source_label="pair")
    assert sample.attitude_wxyz == (1, 0, 0, 0)
    assert sample.position_enu_m == ()
    assert frame["position_valid"] is False
    assert frame["position_enu_m"] == ()


def test_invalid_quaternion_and_nonfinite_pose_are_rejected() -> None:
    with pytest.raises(ValueError, match="unit"):
        PoseSample(0, 0, (), (), (2, 0, 0, 0), (0, 0, 0), "truth")
    with pytest.raises(ValueError, match="non-finite"):
        PoseSample(0, 0, (np.nan, 0, 0), (), (1, 0, 0, 0), (0, 0, 0), "truth")


def test_navigation_display_requires_explicit_mission_and_reference() -> None:
    sample = PoseSample(1, .001, (0, 0, 1), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0),
                        "IDEAL_BENCHMARK", scenario_id="test", mission_state="NAVIGATE",
                        reference_enu_m=(2, 1, 1))
    frame = sample.frame(run_id="nav", sequence=1, source_sha256="a" * 64, source_label="test")
    assert frame["scenario_id"] == "test" and frame["reference_enu_m"] == (2., 1., 1.)
    assert frame["attitude_source"] == "PLANT_TRUTH"
    with pytest.raises(ValueError, match="navigation display"):
        PoseSample(1, .001, (0, 0, 1), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0),
                   "IDEAL_BENCHMARK", scenario_id="test")


def test_tcp_latest_state_and_command_round_trip_without_producer_socket_io() -> None:
    server = DisplayServer(port=0)
    server.start()
    client = socket.create_connection(("127.0.0.1", server.port), timeout=1)
    try:
        for sequence in range(100):
            server.publish({"kind": "state", "sequence": sequence})
        decoder = PacketDecoder()
        received = []
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and not any(m.get("sequence") == 99 for m in received):
            received.extend(decoder.feed(client.recv(65536)))
        assert any(m.get("sequence") == 99 for m in received)
        client.sendall(encode_packet({"kind": "command", "action": "pause"}))
        command = server.commands.get(timeout=1)
        assert command.message["action"] == "pause"
        server.reply(command, {"kind": "ack", "accepted": True})
        received = []
        while time.monotonic() < deadline and not any(m.get("kind") == "ack" for m in received):
            received.extend(decoder.feed(client.recv(65536)))
        assert any(m == {"kind": "ack", "accepted": True} for m in received)
    finally:
        client.close()
        server.close()
