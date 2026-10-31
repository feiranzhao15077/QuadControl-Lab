"""Run-bound, idempotent monitor requests never bypass replay mode or pause gates."""

import queue
from types import SimpleNamespace

from visualization.__main__ import ViewerSession
from visualization.protocol import SCHEMA, PoseSample


def session():
    replies = []
    calls = []
    server = SimpleNamespace(
        commands=queue.Queue(), reply=lambda command, ack: replies.append(ack.copy())
    )
    viewer = ViewerSession.__new__(ViewerSession)
    viewer.server = server
    viewer._seen = {}
    viewer.run_id = "active"
    viewer.current = PoseSample(1, 62.1, (0, 0, 1), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), "ESTIMATED")
    viewer.paused = False
    viewer.completed = False
    viewer.journal = None
    viewer.monitor_replay = SimpleNamespace(
        queue_rebuild=lambda m, t: (calls.append(m.copy()) is None, "queued")
    )
    viewer.publish = lambda: None
    return viewer, replies, calls


def send(viewer, **changes):
    message = {
        "schema": SCHEMA,
        "kind": "command",
        "run_id": "active",
        "request_id": "request-1",
        "action": "rebuild_monitor",
        "expected_record_id": "INITIAL",
        "reason": "operator test",
        **changes,
    }
    viewer.server.commands.put(SimpleNamespace(message=message))
    viewer.commands()


def test_request_is_only_queued_and_duplicate_does_not_consume_another_attempt():
    viewer, replies, calls = session()
    send(viewer)
    send(viewer)
    assert len(calls) == 1 and len(replies) == 2 and replies[0] == replies[1]
    assert replies[0]["accepted"] and replies[0]["outcome"] == "QUEUED"


def test_stale_run_and_paused_or_read_only_modes_never_reach_monitor():
    viewer, replies, calls = session()
    send(viewer, run_id="retired")
    assert not replies[-1]["accepted"] and not calls
    viewer.paused = True
    send(viewer, request_id="paused")
    assert not replies[-1]["accepted"] and not calls
    viewer.paused = False
    viewer.monitor_replay = None
    send(viewer, request_id="readonly")
    assert not replies[-1]["accepted"] and not calls
