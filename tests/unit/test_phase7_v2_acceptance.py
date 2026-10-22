"""V2 held-out catalog/protocol integrity; no sensor or flight pre-screening."""

import hashlib
import json
import math
from collections import Counter
from itertools import pairwise

from navigation.acceptance import GROUPS
from navigation.acceptance import SPEC as OLD_SPEC
from navigation.acceptance_v2 import MODEL_SPEC, SPEC, configuration, generate_catalog
from navigation.forest import canonical
from navigation.full_mission import configuration as base_configuration
from navigation.unknown import navigator_settings
from navigation.world import World
from tools.accept_independent import plan_tasks, summarize


def geometry(row):
    return hashlib.sha256(
        canonical(sorted((b["min_enu_m"], b["max_enu_m"]) for b in row["obstacles"])).encode()
    ).hexdigest()


def test_v2_catalog_is_reproducible_new_and_stratified_without_outcome_filtering():
    catalog = json.loads(SPEC.read_text())
    assert catalog == generate_catalog()
    assert len(catalog["cases"]) == len({r["id"] for r in catalog["cases"]}) == 80
    assert len({r["seed"] for r in catalog["cases"]}) == 80
    assert len({geometry(r) for r in catalog["cases"]}) == 80
    old = json.loads(OLD_SPEC.read_text())
    assert not {geometry(r) for r in catalog["cases"]} & {geometry(r) for r in old["cases"]}
    assert not {r["seed"] for r in catalog["cases"]} & {r["seed"] for r in old["cases"]}
    assert Counter(r["group"] for r in catalog["cases"]) == dict.fromkeys(GROUPS, 20)
    for group in GROUPS:
        assert Counter(
            r["family"] for r in catalog["cases"] if r["group"] == group
        ) == dict.fromkeys(catalog["families"], 4)


def test_v2_geometry_witnesses_are_static_only_and_vertically_reachable():
    for row in json.loads(SPEC.read_text())["cases"]:
        _, _, protocol, case = configuration(row["id"])
        world = World(case, protocol)
        path = row["geometry_witness_enu_m"]
        assert path[0] == case["start_m"] and path[-1] == case["goal_m"]
        assert all(world.line_free(a, b) for a, b in pairwise(path))
        assert sum(math.dist(a, b) for a, b in pairwise(path)) <= 20
        assert all(
            world.line_free([*p[:2], 0.11803867], p, ground_leg=True)
            for p in (case["start_m"], case["goal_m"])
        )
        assert "geometry_witness_enu_m" not in case
        assert (
            not {"reachable", "obstacles", "cases", "geometry_witness_enu_m"}
            & navigator_settings(protocol).keys()
        )


def test_v2_uses_exact_developed_model_and_unchanged_safety_envelope():
    model = json.loads(MODEL_SPEC.read_text())
    base = base_configuration()
    for group in GROUPS:
        _, _, protocol, _ = configuration(f"p7v2_{group}_01")
        assert protocol["navigation"] == {**base["navigation"], **model["navigation_overrides"]}
        assert protocol["sensor"] == {**base["sensor"], **model["sensor_scan_overrides"]}
        for key in (
            "planner",
            "gates",
            "mission",
            "mapping",
            "body_envelope_radius_m",
            "minimum_surface_clearance_m",
            "tracking_budget_m",
            "braking_reserve_m",
            "flight_gate_overrides",
            "reference_limit_overrides",
        ):
            assert protocol[key] == base[key]
        assert "development_scope" not in protocol
        assert (
            protocol["certificate_model_spec_sha256"]
            == hashlib.sha256(MODEL_SPEC.read_bytes()).hexdigest()
        )


def test_v2_denominators_repeats_and_video_identities_are_predeclared():
    catalog = json.loads(SPEC.read_text())
    tasks = plan_tasks(catalog)
    assert len(tasks) == 84 and len({t["case_id"] for t in tasks[:80]}) == 80
    assert all(t["case_id"].startswith("p7v2_") for t in tasks)
    assert [t["case_id"] for t in tasks[80:]] == catalog["repeat_case_ids"]
    assert catalog["unity_video_case_ids"] == [
        "p7v2_known_estimated_01",
        "p7v2_observed_estimated_01",
    ]
    summary = summarize(
        tasks, [{"task": tasks[0], "status": "FAILED"}, {"task": tasks[80], "status": "PASS"}]
    )
    assert summary["primary_finished"] == 1 and summary["primary_passed"] == 0
    assert summary["repeat_finished"] == 1 and summary["groups"]["known_truth"]["failed"] == 1
    assert all(g["declared"] == 20 for g in summary["groups"].values())
