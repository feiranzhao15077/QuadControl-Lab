"""Coverage composition changes only the predeclared task inputs."""

import copy
from types import SimpleNamespace

from tools import accept_async_curve_coverage as coverage


def spec():
    return coverage.read(coverage.ROOT / "configs/autonomy/async_curve_coverage_v1.json")


def test_case_settings_are_isolated_and_thresholds_only_tighten():
    frozen = spec()
    original = copy.deepcopy(frozen)
    backend = coverage.read(coverage.ROOT / frozen["backend_protocol"])
    for task in frozen["tasks"]:
        effective = coverage.case_spec(frozen, task)
        assert effective["gates"] == {
            **backend["gates"],
            "minimum_active_splices": task["minimum_active_splices"],
        }
        assert effective["gates"]["minimum_active_splices"] >= 3
        assert effective["settings"] == {
            **backend["settings"],
            "targets_enu_m": task["targets_enu_m"],
        }
        effective["settings"]["targets_enu_m"][0][0] = -100.0
    assert frozen == original


def test_declared_noise_cases_reach_mission_without_geometry_or_limit_changes(monkeypatch):
    frozen = spec()
    calls = []

    def mission(tier, flight_task, base, continuous, sight, **options):
        from navigation.guarded_forest_development import configuration

        protocol = configuration(tier["base_case_id"])[2]
        calls.append((tier, flight_task, options))
        return SimpleNamespace(protocol=protocol)

    monkeypatch.setattr(coverage, "AsyncCurveMission", mission)
    for task in frozen["tasks"]:
        actual = coverage.make_mission(frozen, task)
        tier, flight_task, options = calls[-1]
        baseline = coverage.read(
            coverage.ROOT / "configs/autonomy/curve_speed_100_sparse_original_start_v1.json"
        )
        assert tier == {
            **baseline,
            "protocol_id": frozen["protocol_id"] + "-" + task["id"],
            "base_case_id": task["base_case_id"],
        }
        assert flight_task == {**baseline["tasks"][0], "id": task["id"]}
        assert actual.protocol["async_coverage"]["task"] == task
        assert options["role"] == "nominal"
