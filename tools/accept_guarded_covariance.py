"""Twelve predeclared regression attempts; flight pass and precision refusal differ."""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import threading
import traceback
import uuid
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from navigation.forest import ROOT
from navigation.guarded_covariance_development import SPEC
from tools.accept_covariance import TESTS as PREVIOUS_TESTS
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_noise import audit as noise_audit
from tools.audit_takeoff import audit as startup_audit
from visualization.journal import source_snapshot

TESTS = (*PREVIOUS_TESTS, "tests/unit/test_guarded_covariance.py")


def run(output_root, *, forest=False, workers=2, forest_level=1, forest_speed=False,
        position_transport=False, delayed_position=False):
    if workers not in range(1, 5):
        raise ValueError("Use one to four independent task workers")
    if forest_level != 1 and not forest:
        raise ValueError("Forest level requires forest mode")
    if forest_speed and (not forest or forest_level != 2):
        raise ValueError("Speed ladder requires forest level 2")
    if position_transport and (not forest or forest_level != 2 or forest_speed):
        raise ValueError("Position transport requires L2 without speed-ladder mode")
    if delayed_position and (not forest or forest_level != 2 or forest_speed or position_transport):
        raise ValueError("Delayed position requires L2 without other experiment modes")
    selected_spec = SPEC
    module = "navigation.guarded_covariance_development"
    tests_to_run = TESTS
    if forest:
        from navigation.guarded_forest_development import SPEC as selected_spec
        if forest_level == 2:
            from navigation.guarded_forest_development import SPEC_LEVEL2 as selected_spec
        elif forest_level != 1:
            raise ValueError("Only forest levels 1 and 2 are supported")

        module = "navigation.guarded_forest_development"
        tests_to_run = (*TESTS, "tests/unit/test_forest_level1.py",
                        "tests/unit/test_guarded_forest.py")
        if forest_level == 2:
            tests_to_run += ("tests/unit/test_forest_level2.py",)
        if forest_speed:
            from navigation.guarded_forest_development import SPEC_SPEED as selected_spec

            tests_to_run += ("tests/unit/test_forest_speed.py",)
        if position_transport:
            from navigation.guarded_forest_development import SPEC_TRANSPORT as selected_spec

            tests_to_run += ("tests/unit/test_forest_speed.py", "tests/unit/test_position_transport.py")
        if delayed_position:
            from navigation.guarded_forest_development import SPEC_DELAYED as selected_spec

            tests_to_run += ("tests/unit/test_forest_speed.py", "tests/unit/test_position_transport.py",
                             "tests/unit/test_delayed_position_fusion.py")
    folder = output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    spec = json.loads(selected_spec.read_text())
    source = source_snapshot(ROOT, folder / "source.zip")
    tests = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in tests_to_run}
    test_run = subprocess.run(
        [sys.executable, "-m", "pytest", *tests_to_run, "-q", f"--junitxml={folder / 'unit-tests.xml'}"],
        cwd=ROOT, capture_output=True, text=True, check=False,
    )
    (folder / "unit-tests.log").write_text(test_run.stdout + test_run.stderr)
    if test_run.returncode:
        raise RuntimeError(f"Unit tests failed: {folder / 'unit-tests.log'}")
    previous_path, baselines = None, {}
    if not forest:
        previous_path = Path(json.loads(
            (ROOT / "results/autonomy/covariance_matching_development.json").read_text()
        )["campaign"])
        baselines = {r["task"]["id"]: r for r in json.loads(previous_path.read_text())["results"]}
    manifest = folder / "manifest.json"
    m = dict(status="RUNNING", protocol=spec, source=source, tests_sha256=tests,
             baseline_manifest=str(previous_path) if previous_path else None, results=[])
    lock = threading.Lock()

    def guard():
        for name, digest in {**source["source_sha256"], **tests}.items():
            assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, name

    def save():
        temporary = manifest.with_suffix(".tmp")
        temporary.write_text(json.dumps(m, indent=2))
        temporary.replace(manifest)

    def job(task):
        record = dict(task=task, status="FAILED_EVIDENCE")
        try:
            guard()
            assert shutil.disk_usage(output_root).free > 3 * 1024**3
            destination = folder / task["id"]
            destination.mkdir()
            command = [sys.executable, "-m", module,
                       "--case", task["id"], "--output-root", str(destination)]
            with (destination / "process.log").open("x") as stream:
                child = subprocess.run(command, cwd=ROOT, stdout=stream,
                                       stderr=subprocess.STDOUT,
                                       timeout=7200 if forest and forest_level == 2 else 3600,
                                       check=False)
            result_paths = list(destination.glob("noise-case-*/result.json"))
            assert len(result_paths) == 1
            result = json.loads(result_paths[0].read_text())
            path = Path(result["manifest"])
            physical = json.loads(path.read_text())
            record.update(physical_manifest=str(path), flight_status=physical["status"],
                          reason=physical["reason"], state_sha256=physical["state_sha256"],
                          noise_trace_sha256=hashlib.sha256(
                              path.with_name("measurement-noise.jsonl").read_bytes()).hexdigest(),
                          sample_count=physical["sample_count"])
            assert physical["source"]["source_sha256"] == source["source_sha256"]
            assert child.returncode == (0 if physical["status"] == "COMPLETED" else 1)
            if forest_speed or position_transport or delayed_position:
                # Independent audit processes avoid serializing four CPU-heavy
                # Python replays under the orchestrator's interpreter lock.
                with (destination / "audit-process.log").open("x") as stream:
                    audited = subprocess.run(
                        [sys.executable, "-m", "tools.audit_position_transport" if (position_transport or delayed_position)
                         else "tools.audit_forest_speed", "--manifest",
                         str(path), "--case", task["id"]], cwd=ROOT, stdout=stream,
                        stderr=subprocess.STDOUT, timeout=7200, check=False,
                    )
                assert audited.returncode == 0, f"Evidence audit failed: {destination}"
                record.update(json.loads(path.with_name(
                    "position-transport-evidence-audit.json" if (position_transport or delayed_position)
                    else "speed-evidence-audit.json").read_text()))
            else:
                record["noise_audit"] = noise_audit(path, task["id"], guarded=True, forest=forest)
                record["startup_audit"] = startup_audit(path)
                if forest or "observed" in task["id"]:
                    record["bootstrap_audit"] = bootstrap_audit(path)
            if forest:
                from navigation.guarded_forest_development import configuration
                from navigation.forest import configuration as forest_configuration

                _, _, expected_protocol, expected_case = configuration(task["id"])
                scene = json.loads(path.with_name("world.json").read_text())
                assert scene["obstacles"] == expected_case["obstacles"]
                assert scene["forest"]["geometry_sha256"] == expected_protocol[
                    "guarded_forest"
                ]["geometry_sha256"]
                forest_spec, _, _ = forest_configuration(forest_level)
                assert scene["forest"]["level"] == forest_level
                assert scene["forest"]["tree_count"] == len(forest_spec["trees"])
                solids = len(forest_spec["obstacles"])
                assert len(scene["forest"]["component_ids"]) == len(scene["obstacles"]) == solids
                record["forest_solids_verified"] = solids
                if forest_level == 2 and physical["status"] == "COMPLETED":
                    gates = forest_spec["gates"]
                    nav = physical["observed_navigation"]
                    assert nav["local_plans"] >= gates["minimum_local_plans"]
                    assert nav["map_revisions"] >= gates["minimum_map_revisions"]
                    record["level2_original_navigation_gates_verified"] = True
            if task["expectation"] == "PRECISION_REFUSAL":
                assert physical["status"] == "FAILED"
                assert "LOCALIZATION_PRECISION_INSUFFICIENT" in physical["reason"]
                assert physical["sample_count"] == physical["accepted_controller_count"] == 0
                record["outcome"] = "SAFE_PRECISION_REFUSAL_NOT_A_FLIGHT_PASS"
            elif task["expectation"] == "ESTIMATOR_REFUSAL":
                assert physical["status"] == "FAILED"
                assert task["expected_reason"] in physical["reason"]
                record["outcome"] = "EXPECTED_ESTIMATOR_REFUSAL_NOT_LANDING_PASS"
            else:
                assert physical["status"] == "COMPLETED", physical["reason"]
                record["outcome"] = "FULL_FLIGHT_PASS"
            if task["expectation"] == "DIGEST_IDENTICAL":
                baseline = baselines[task["base_covariance_task_id"]]
                assert all(record[k] == baseline[k] for k in ("state_sha256", "noise_trace_sha256"))
                record["legacy_identical"] = True
            guard()
            record["status"] = "PASS"
        except Exception as error:
            record.update(error=repr(error), traceback=traceback.format_exc())
        with lock:
            m["results"].append(record)
            save()
            print(json.dumps(dict(finished=len(m["results"]), total=len(spec["tasks"]),
                                  task=task["id"], status=record["status"],
                                  outcome=record.get("outcome"), error=record.get("error"))), flush=True)

    save()
    print(json.dumps(dict(campaign=str(manifest), tests=test_run.stdout.strip())), flush=True)
    stages = spec.get("speed_stages_mps", [None])
    m["stages"] = []
    for speed in stages:
        tasks = [t for t in spec["tasks"]
                 if speed is None or t["reference_speed_mps"] == speed]
        with ThreadPoolExecutor(max_workers=workers) as pool:
            list(pool.map(job, tasks))
        by_id = {r["task"]["id"]: r for r in m["results"]}
        for task in tasks:
            if task.get("repeat_of"):
                r, primary = by_id[task["id"]], by_id[task["repeat_of"]]
                r["repeat_identical"] = all(r.get(k) == primary.get(k) for k in
                                            ("state_sha256", "noise_trace_sha256", "flight_status"))
        passed_stage = all(by_id[t["id"]]["status"] == "PASS"
                           and by_id[t["id"]].get("repeat_identical", True) for t in tasks)
        m["stages"].append(dict(reference_speed_mps=speed,
                                status="PASS" if passed_stage else "FAILED"))
        save()
        if forest_speed and not passed_stage:
            m["not_run_after_failed_stage"] = [t["id"] for t in spec["tasks"]
                                               if t["id"] not in by_id]
            break
    guard()
    by_id = {r["task"]["id"]: r for r in m["results"]}
    for r in m["results"]:
        if r["task"].get("repeat_of"):
            primary = by_id[r["task"]["repeat_of"]]
            r["repeat_identical"] = all(r.get(k) == primary.get(k) for k in
                                        ("state_sha256", "noise_trace_sha256", "flight_status"))
    m["summary"] = dict(
        attempts=len(m["results"]),
        evidence_passed=sum(r["status"] == "PASS" for r in m["results"]),
        full_flight_passes=sum(r.get("outcome") == "FULL_FLIGHT_PASS" for r in m["results"]),
        precision_refusals=sum(r.get("outcome") == "SAFE_PRECISION_REFUSAL_NOT_A_FLIGHT_PASS"
                              for r in m["results"]),
        expected_estimator_refusals=sum(
            r.get("outcome") == "EXPECTED_ESTIMATOR_REFUSAL_NOT_LANDING_PASS" for r in m["results"]),
        repeat_identical=sum(r.get("repeat_identical", False) for r in m["results"]),
    )
    passed = len(m["results"]) == len(spec["tasks"]) and all(
        r["status"] == "PASS" and r.get("repeat_identical", True) for r in m["results"]
    )
    m["status"] = (
        "GUARDED_FOREST_REGRESSION_PASS" if passed else "GUARDED_FOREST_REGRESSION_FAILED"
    ) if forest else ("GUARDED_REGRESSION_PASS" if passed else "GUARDED_REGRESSION_FAILED")
    save()
    print(json.dumps(dict(manifest=str(manifest), status=m["status"], summary=m["summary"])), flush=True)
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--forest", action="store_true", help="Run frozen joint noise/forest tasks")
    parser.add_argument("--workers", type=int, choices=range(1, 5), default=2)
    parser.add_argument("--forest-level", type=int, choices=(1, 2), default=1)
    parser.add_argument("--forest-speed", action="store_true",
                        help="Run sequential .18/.20 m/s L2 stages with unchanged gates")
    parser.add_argument("--position-transport", action="store_true",
                        help="Characterize L2 position delay and dropout at .18 m/s")
    parser.add_argument("--delayed-position", action="store_true",
                        help="Validate bounded position rewind/replay on the original L2 path")
    args = parser.parse_args()
    expected = "GUARDED_FOREST_REGRESSION_PASS" if args.forest else "GUARDED_REGRESSION_PASS"
    if args.forest_level != 1 and not args.forest:
        parser.error("--forest-level requires --forest")
    if args.forest_speed and (not args.forest or args.forest_level != 2):
        parser.error("--forest-speed requires --forest --forest-level 2")
    if args.position_transport and (not args.forest or args.forest_level != 2 or args.forest_speed):
        parser.error("--position-transport requires L2 and excludes --forest-speed")
    if args.delayed_position and (not args.forest or args.forest_level != 2
                                 or args.forest_speed or args.position_transport):
        parser.error("--delayed-position requires L2 and excludes other experiment modes")
    if run(args.output_root, forest=args.forest, workers=args.workers,
           forest_level=args.forest_level, forest_speed=args.forest_speed,
           position_transport=args.position_transport, delayed_position=args.delayed_position)["status"] != expected:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
