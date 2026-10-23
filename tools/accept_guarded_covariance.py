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


def run(output_root):
    folder = output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    spec = json.loads(SPEC.read_text())
    source = source_snapshot(ROOT, folder / "source.zip")
    tests = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in TESTS}
    test_run = subprocess.run(
        [sys.executable, "-m", "pytest", *TESTS, "-q", f"--junitxml={folder / 'unit-tests.xml'}"],
        cwd=ROOT, capture_output=True, text=True, check=False,
    )
    (folder / "unit-tests.log").write_text(test_run.stdout + test_run.stderr)
    if test_run.returncode:
        raise RuntimeError(f"Unit tests failed: {folder / 'unit-tests.log'}")
    previous_path = Path(json.loads(
        (ROOT / "results/autonomy/covariance_matching_development.json").read_text()
    )["campaign"])
    baselines = {r["task"]["id"]: r for r in json.loads(previous_path.read_text())["results"]}
    manifest = folder / "manifest.json"
    m = dict(status="RUNNING", protocol=spec, source=source, tests_sha256=tests,
             baseline_manifest=str(previous_path), results=[])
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
            command = [sys.executable, "-m", "navigation.guarded_covariance_development",
                       "--case", task["id"], "--output-root", str(destination)]
            with (destination / "process.log").open("x") as stream:
                child = subprocess.run(command, cwd=ROOT, stdout=stream,
                                       stderr=subprocess.STDOUT, timeout=3600, check=False)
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
            record["noise_audit"] = noise_audit(path, task["id"], guarded=True)
            record["startup_audit"] = startup_audit(path)
            if "observed" in task["id"]:
                record["bootstrap_audit"] = bootstrap_audit(path)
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
    with ThreadPoolExecutor(max_workers=2) as pool:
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
    m["status"] = "GUARDED_REGRESSION_PASS" if all(
        r["status"] == "PASS" and r.get("repeat_identical", True) for r in m["results"]
    ) else "GUARDED_REGRESSION_FAILED"
    save()
    print(json.dumps(dict(manifest=str(manifest), status=m["status"], summary=m["summary"])), flush=True)
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run(args.output_root)["status"] != "GUARDED_REGRESSION_PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
