"""Reuse immutable validation only; body checks, hash checks and cache bounds remain."""

import hashlib
import json

import pytest

from visualization import protocol as display


def make(raw, digest=None, **changes):
    return display.PoseSample(
        1, .001, (0, 0, 1), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), "ESTIMATED",
        world_json=raw, world_sha256=digest or hashlib.sha256(raw.encode()).hexdigest(),
        **changes,
    )


def test_repeated_world_is_parsed_once_but_each_body_is_still_checked(monkeypatch):
    display._check_small_world.cache_clear()
    original = json.loads
    calls = []

    def parse(raw):
        calls.append(raw)
        return original(raw)

    monkeypatch.setattr(display.json, "loads", parse)
    raw = '{"schema":"quadcontrol.world.v1"}'
    make(raw)
    make(raw)
    assert len(calls) == 1
    with pytest.raises(ValueError, match="reference"):
        make(raw, scenario_id="invalid", mission_state="READY")


def test_changed_content_cannot_reuse_a_valid_digest_or_schema():
    display._check_small_world.cache_clear()
    raw = '{"schema":"quadcontrol.world.v1"}'
    good = make(raw)
    with pytest.raises(ValueError, match="hash mismatch"):
        make(raw + " ", good.world_sha256)
    with pytest.raises(ValueError, match="schema"):
        make('{"schema":"wrong"}')


def test_cache_retains_at_most_four_small_documents_and_no_large_document():
    display._check_small_world.cache_clear()
    for i in range(8):
        make(json.dumps({"schema": "quadcontrol.world.v1", "revision": i}))
    assert display._check_small_world.cache_info().currsize == 4
    before = display._check_small_world.cache_info()
    make(json.dumps({"schema": "quadcontrol.world.v1", "padding": "x" * 65536}))
    assert display._check_small_world.cache_info() == before
