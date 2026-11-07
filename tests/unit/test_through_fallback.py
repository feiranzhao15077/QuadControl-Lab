"""Exact-numeric rejection gate and actual role composition before timed flights."""

import copy
import json
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from tools.accept_rolling import read
from tools.accept_through_fallback import SPEC, make_mission, worker_reply
from tools.audit_through_fallback import compare_numeric


def test_only_the_optional_proposal_role_changes_and_one_broker_is_reused(monkeypatch):
    from navigation import through_live

    brokers = []

    class Broker:
        def __init__(self, **kwargs):
            brokers.append(self)
            self.future = None

        def close(self):
            pass

    monkeypatch.setattr(through_live, "ThroughProposalProcess", Broker)
    spec = read(SPEC)
    protocols = []
    for task in spec["tasks"]:
        mission = make_mission(spec, task)
        assert mission.navigator.async_role == task["role"]
        assert mission.navigator.broker is brokers[-1]
        assert mission.case["start_m"] == [-3., 0., 2.5]
        assert mission.case["goal_m"] == [3., 0., 2.5]
        protocol = copy.deepcopy(mission.protocol)
        protocol.pop("protocol_id")
        protocol.pop("through_fallback")
        protocol["through_live"].pop("role")
        # Task identifiers differ; the numeric scenario and all physical inputs match.
        protocol["reachable"][0].pop("id")
        protocol["curve_speed_experiment"].pop("id")
        protocols.append(protocol)
        mission.navigator.close()
    assert len(brokers) == 3
    assert protocols[0] == protocols[1] == protocols[2]


def test_state_hash_alone_cannot_hide_changed_control_or_sensor_file(tmp_path):
    before, after = tmp_path / "before", tmp_path / "after"
    before.mkdir()
    after.mkdir()
    for folder in (before, after):
        (folder / "manifest.json").write_text(
            json.dumps({"state_sha256": "same", "sample_count": 10}), encoding="utf-8")
        (folder / "controls.jsonl").write_bytes(b"unchanged\n")
    assert compare_numeric(after / "manifest.json", before / "manifest.json",
                           ["controls.jsonl"])
    (after / "controls.jsonl").write_bytes(b"changed!\n")
    with pytest.raises(AssertionError, match="controls"):
        compare_numeric(after / "manifest.json", before / "manifest.json", ["controls.jsonl"])


def test_unfinished_worker_is_not_mistaken_for_a_late_result(tmp_path):
    future = Future()
    mission = SimpleNamespace(navigator=SimpleNamespace(broker=SimpleNamespace(future=future)))
    with pytest.raises(AssertionError, match="not completed"):
        worker_reply(mission, tmp_path, "late")
    future.set_result({"accepted": False, "reason": "WORKER_DEADLINE"})
    worker_reply(mission, tmp_path, "late")
    assert (tmp_path / "worker-reply.pkl").is_file()
