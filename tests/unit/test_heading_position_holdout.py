"""Fresh-map inputs and paired authority evidence must fail closed."""

import copy
import json

import pytest

from navigation.recovery_independent import configuration
from navigation.world import World
from tools import accept_heading_position_holdout as study


def specification():
    return json.loads(study.SPEC.read_text())


def test_all_frozen_maps_are_free_without_simulating_candidate_flights():
    spec = specification()
    checks = study.preflight(spec)
    assert len(checks) == 20
    assert all(c["known_map_envelope_free"] for c in checks.values())
    assert len({s["case_sha256"] for s in spec["scenes"]}) == 2
    assert all(len(s["case"]["obstacles"]) == 40 for s in spec["scenes"])


@pytest.mark.parametrize("bad", ["geometry", "pair_seed", "pair_scene", "duplicate", "missing"])
def test_preflight_rejects_unfrozen_geometry_or_invalid_pair(bad):
    spec = specification()
    if bad == "geometry":
        spec["scenes"][0]["case"]["obstacles"][0]["min_enu_m"][0] += 0.1
    elif bad == "pair_seed":
        spec["tasks"][1]["noise_seed"] += 1
    elif bad == "pair_scene":
        spec["tasks"][1]["scene_id"] = spec["scenes"][1]["case"]["id"]
    elif bad == "duplicate":
        spec["tasks"][1]["id"] = spec["tasks"][0]["id"]
    else:
        spec["tasks"].pop()
    with pytest.raises(ValueError):
        study.preflight(spec)


def test_explicit_scene_and_seeds_reach_the_formal_harness(monkeypatch, tmp_path):
    spec = specification()
    original = copy.deepcopy(spec)
    task = spec["tasks"][1]
    seen = {}

    def fake_run(task_arg, effective, certificate, folder, *, physical_case):
        seen.update(spec=effective, case=physical_case, task=task_arg)
        physical_case["start_m"][0] = 999
        return {"id": task_arg["id"]}

    monkeypatch.setattr(study, "run_case", fake_run)
    assert study.execute(task, spec, {}, tmp_path)["id"] == task["id"]
    assert seen["spec"]["noise_seed"] == task["noise_seed"]
    assert seen["spec"]["heading_seed"] == task["heading_seed"]
    assert seen["case"]["id"] == task["scene_id"]
    assert spec == original


@pytest.mark.parametrize("bad", [None, "scene", "noise", "heading", "reference"])
def test_actual_manifest_inputs_are_verified(bad):
    spec = specification()
    task = spec["tasks"][1]
    _, case = study.inputs(spec, task)
    _, _, inherited, _, _ = configuration("independent_1_38")
    _, h = World(case, inherited).payload([case["start_m"]])
    manifest = {
        "world_sha256": h,
        "estimated_protocol": {
            "measurement_noise": {"seed": task["noise_seed"]},
            "heading_perturbation": {"seed": task["heading_seed"]},
            "heading_shadow": copy.deepcopy(task["heading_shadow"]),
        },
    }
    if bad == "scene":
        manifest["world_sha256"] = "old-map"
    elif bad in ("noise", "heading"):
        key = "measurement_noise" if bad == "noise" else "heading_perturbation"
        manifest["estimated_protocol"][key]["seed"] -= 1
    elif bad == "reference":
        manifest["estimated_protocol"]["heading_shadow"]["sensor"]["seed"] -= 1
    assert all(study.input_checks(manifest, spec, task).values()) == (bad is None)


@pytest.mark.parametrize(
    "bad", [None, "lost_attempt", "failed_case", "lost_pair", "changed_source"]
)
def test_final_gate_never_drops_a_failure_or_missing_authority_comparison(bad):
    spec = specification()
    result = {
        "results": [{"id": t["id"], "status": "CASE_PASS"} for t in spec["tasks"]],
        "physical_trial_count": 20,
        "physical_manifest_count": 20,
        "no_control_authority_pairs": [{"passed": True} for _ in range(11)],
        "source_unchanged": True,
    }
    if bad == "lost_attempt":
        result["physical_manifest_count"] -= 1
    elif bad == "failed_case":
        result["results"][0]["status"] = "CASE_FAIL"
    elif bad == "lost_pair":
        result["no_control_authority_pairs"].pop()
    elif bad == "changed_source":
        result["source_unchanged"] = False
    assert all(study.final_checks(result, spec).values()) == (bad is None)
