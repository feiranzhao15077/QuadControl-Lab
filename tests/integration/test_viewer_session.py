"""Real TCP controls, paused timestamps, run replacement and durable reset evidence."""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time

from visualization.__main__ import ViewerSession
from visualization.protocol import SCHEMA, PacketDecoder, encode_packet
from visualization.transport import DisplayServer


def test_commands_are_acknowledged_at_boundaries_and_old_runs_cannot_reset_new_runs(tmp_path):
    source = tmp_path / "source.json"
    source.write_text(json.dumps({"trajectory": [{
        "state_index": index, "timestamp": index * .05,
        "attitude_truth": [1, 0, 0, 0], "angular_velocity_truth": [0, 0, 0],
        "source_mode": "ESTIMATED_ATTITUDE_LOOP",
    } for index in range(1, 41)]}))
    server = DisplayServer(port=0)
    server.start()
    args = argparse.Namespace(source=source, autoplay=False, output_root=tmp_path / "runs",
                              duration=2, attitude_step=False, once=False)
    session = ViewerSession(args, server)
    errors = []

    def run():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception as error:
            errors.append(error)

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    client = socket.create_connection(("127.0.0.1", server.port), timeout=2)
    client.settimeout(.1)
    decoder = PacketDecoder()
    inbox = []

    def receive(predicate):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            for index, message in enumerate(inbox):
                if predicate(message):
                    return inbox.pop(index)
            try:
                inbox.extend(decoder.feed(client.recv(65536)))
            except TimeoutError:
                continue
        raise AssertionError("No expected packet received")

    def command(action, run_id, request_id):
        client.sendall(encode_packet({"schema": SCHEMA, "kind": "command", "action": action,
                                      "run_id": run_id, "request_id": request_id}))
        return receive(lambda m: m.get("request_id") == request_id)

    try:
        first = receive(lambda m: m.get("kind") == "state")
        run_id = first["run_id"]
        assert first["playback_state"] == "PAUSED"
        assert first["position_valid"] is False
        assert command("play", "wrong-run", "bad")["accepted"] is False
        assert command("play", run_id, "play")["accepted"] is True
        receive(lambda m: m.get("playback_state") == "RUNNING")
        ack = command("pause", run_id, "pause")
        assert ack["accepted"] is True
        paused = receive(lambda m: m.get("playback_state") == "PAUSED"
                         and m.get("sequence", 0) > first["sequence"])
        inbox.clear()
        heartbeat = receive(lambda m: m.get("playback_state") == "PAUSED")
        assert heartbeat["sim_time_s"] == paused["sim_time_s"] == ack["sim_time_s"]
        assert command("reset", run_id, "reset")["accepted"] is True
        new = receive(lambda m: m.get("kind") == "state" and m.get("run_id") != run_id)
        assert new["playback_state"] == "PAUSED"
        assert command("reset", run_id, "old-reset")["accepted"] is False
    finally:
        session.stop.set()
        worker.join(timeout=3)
        client.close()
        server.close()
    assert not worker.is_alive()
    assert errors == []
    manifests = [json.loads(p.read_text()) for p in args.output_root.glob("*/manifest.json")]
    assert sorted(m["status"] for m in manifests) == ["INTERRUPTED", "RESET_ABORTED"]
    assert len({m["run_id"] for m in manifests}) == 2
    assert all(m["source"]["source_sha256"] for m in manifests)
