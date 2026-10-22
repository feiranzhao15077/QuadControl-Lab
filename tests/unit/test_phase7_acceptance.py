"""Held-out catalog integrity and orchestration semantics; no acceptance flight pre-screening."""

import copy
import hashlib
import json
import math
from collections import Counter
from itertools import pairwise

import numpy as np

from navigation.acceptance import GROUPS, ROOT, SPEC, configuration, generate_case, generate_catalog
from navigation.forest import canonical
from navigation.full_mission import FullMission
from navigation.full_mission import configuration as base_configuration
from navigation.known_map import prepare
from navigation.world import World
from tools.accept_independent import plan_tasks, summarize


def test_catalog_is_exactly_reproducible_and_has_80_independent_identities():
    catalog = json.loads(SPEC.read_text())
    assert catalog == generate_catalog()
    assert Counter(r["group"] for r in catalog["cases"]) == dict.fromkeys(GROUPS, 20)
    assert len({r["id"] for r in catalog["cases"]}) == 80
    assert len({r["seed"] for r in catalog["cases"]}) == 80
    assert (
        len(
            {
                hashlib.sha256(canonical(r["obstacles"]).encode()).hexdigest()
                for r in catalog["cases"]
            }
        )
        == 80
    )
    for g in GROUPS:
        assert Counter(r["family"] for r in catalog["cases"] if r["group"] == g) == dict.fromkeys(
            catalog["families"], 4
        )


def test_all_frozen_cases_have_static_reachability_and_ground_corridor_witnesses():
    catalog = json.loads(SPEC.read_text())
    for row in catalog["cases"]:
        _, _, protocol, case = configuration(row["id"])
        world = World(case, protocol)
        witness = row["geometry_witness_enu_m"]
        assert witness[0] == case["start_m"] and witness[-1] == case["goal_m"]
        assert all(world.line_free(a, b) for a, b in pairwise(witness))
        assert sum(math.dist(a, b) for a, b in pairwise(witness)) <= 20
        for point in (case["start_m"], case["goal_m"]):
            assert world.line_free([*point[:2], 0.11803867], point, ground_leg=True)


def test_new_geometry_is_not_a_development_case_with_a_new_id():
    catalog = json.loads(SPEC.read_text())

    def digest(obstacles):
        geometry = sorted((tuple(b["min_enu_m"]), tuple(b["max_enu_m"])) for b in obstacles)
        return hashlib.sha256(canonical(geometry).encode()).hexdigest()

    old = set()
    for p in (ROOT / "configs/autonomy").glob("*.json"):
        if p == SPEC:
            continue
        doc = json.loads(p.read_text())
        if "obstacles" in doc:
            old.add(digest(doc["obstacles"]))
        for name in ("reachable", "cases"):
            for row in doc.get(name, []):
                if "obstacles" in row:
                    old.add(digest(row["obstacles"]))
    assert not {digest(r["obstacles"]) for r in catalog["cases"]} & old


def test_every_group_preserves_the_frozen_full_mission_envelope():
    base = base_configuration()
    ignored = {
        "protocol_id",
        "frozen_before_first_experiment",
        "reachable",
        "hold_s",
        "acceptance_catalog_sha256",
        "acceptance_group",
        "acceptance_case_sha256",
    }
    for g in GROUPS:
        _, _, protocol, _ = configuration(f"p7_{g}_01")
        assert {k: v for k, v in protocol.items() if k not in ignored} == {
            k: v for k, v in base.items() if k not in ignored
        }


def test_nonacceptance_fixture_uses_complete_known_map_or_observation_only_interface():
    # Separate seed is not one of the 80 frozen scenario identities.
    row = generate_case("observed_estimated", 1, 1901)
    protocol = copy.deepcopy(base_configuration())
    case = {k: row[k] for k in ("id", "start_m", "goal_m", "obstacles", "takeoff_land")}
    protocol["reachable"] = [case]
    base = json.loads(SPEC.with_name("phase2_truth_navigation.json").read_text())
    observed = FullMission(case, protocol, True, base)
    nav = observed.navigator
    assert nav.source == "ESTIMATED" and not hasattr(nav, "world")
    assert (
        not {"obstacles", "reachable", "cases", "geometry_witness_enu_m", "acceptance_group"}
        & nav.protocol.keys()
    )
    known_protocol = copy.deepcopy(protocol)
    known_protocol["hold_s"] = 6.0
    known = prepare(case, known_protocol)
    assert known.scenario["start_on_ground"] and known.scenario["land"]
    adjusted = {
        **base,
        "reference_limits": {
            **base["reference_limits"],
            **known_protocol["reference_limit_overrides"],
        },
    }
    plan = known.reference(np.array([*case["start_m"][:2], 0.11803867]), adjusted)
    assert plan.time < 450 and known.planning["length_m"] <= 20


def test_all_primary_failures_stay_in_the_denominator_and_repeats_are_separate():
    catalog = json.loads(SPEC.read_text())
    tasks = plan_tasks(catalog)
    assert len(tasks) == 84 and all(t["role"] == "primary" for t in tasks[:80])
    assert len({t["case_id"] for t in tasks[:80]}) == 80
    results = [
        {"task": tasks[0], "status": "FAILED"},
        {"task": tasks[1], "status": "PASS"},
        {"task": tasks[80], "status": "PASS"},
    ]
    report = summarize(tasks, results)
    assert (
        report["primary_finished"] == 2
        and report["primary_passed"] == 1
        and report["repeat_finished"] == 1
    )
    assert all(r["declared"] == 20 for r in report["groups"].values())
    assert report["groups"][tasks[0]["group"]]["failed"] == 1
