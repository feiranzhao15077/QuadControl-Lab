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


def run(output_root, *, forest=False, workers=2, forest_level=1):
    if workers not in range(1, 5):
        raise ValueError("Use one to four independent task workers")
    if forest_level != 1 and not forest:
        raise ValueError("Forest level requires forest mode")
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
                if forest_level == 2:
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
    with ThreadPoolExecutor(max_workers=workers) as pool:
        list(pool.map(job, spec["tasks"]))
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
        repeat_identical=sum(r.get("repeat_identical", False) for r in m["results"]),
    )
    passed = all(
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
    args = parser.parse_args()
    expected = "GUARDED_FOREST_REGRESSION_PASS" if args.forest else "GUARDED_REGRESSION_PASS"
    if args.forest_level != 1 and not args.forest:
        parser.error("--forest-level requires --forest")
    if run(args.output_root, forest=args.forest, workers=args.workers,
           forest_level=args.forest_level)["status"] != expected:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
