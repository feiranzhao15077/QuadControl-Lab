"""Frozen covariance characterization: full successes and all failures retained."""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import threading
import traceback
import uuid
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from navigation.covariance_development import SPEC
from navigation.forest import ROOT
from tools.accept_sensor_noise import TESTS as NOISE_TESTS
from tools.audit_bootstrap import audit as proof_audit
from tools.audit_noise import audit as noise_audit
from tools.audit_takeoff import audit as startup_audit
from visualization.journal import source_snapshot

TESTS = (
    *NOISE_TESTS,
    "tests/unit/test_pose_bounded_bootstrap.py",
    "tests/unit/test_free_volume.py",
    "tests/unit/test_takeoff_startup.py",
    "tests/unit/test_covariance_matching.py",
)


def run(output_root):
    spec = json.loads(SPEC.read_text())
    old_index = json.loads((ROOT / "results/autonomy/takeoff_startup_development.json").read_text())
    old_report_path = Path(old_index["campaign"])
    old = json.loads(old_report_path.read_text())
    baselines = {r["task"]["id"]: r for r in old["results"]}
    # Validate the historical schema and every baseline path before launching anything.
    for t in spec["tasks"]:
        previous = Path(baselines[t["base_takeoff_task_id"]]["physical_manifest"])
        assert previous.is_file()
        assert (
            json.loads(previous.read_text())["state_sha256"]
            == baselines[t["base_takeoff_task_id"]]["state_sha256"]
        )
    folder = output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    source = source_snapshot(ROOT, folder / "source.zip")
    tests = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in TESTS}
    for name in TESTS:
        target = folder / "tests" / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / name, target)
    m = {
        "status": "RUNNING",
        "protocol": spec,
        "protocol_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "source": source,
        "test_sha256": tests,
        "baseline_report": str(old_report_path),
        "baseline_report_sha256": hashlib.sha256(old_report_path.read_bytes()).hexdigest(),
        "results": [],
        "unity_preselected_case": spec["unity_preselected_case"],
    }
    manifest = folder / "manifest.json"
    lock = threading.Lock()

    def save():
        temporary = manifest.with_suffix(".tmp")
        temporary.write_text(json.dumps(m, indent=2))
        temporary.replace(manifest)

    def guard():
        for name, expected in {**source["source_sha256"], **tests}.items():
            assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == expected, name

    def job(t):
        destination = folder / "tasks" / t["id"]
        destination.mkdir(parents=True, exist_ok=False)
        record = {"task": t, "status": "FAILED_EVIDENCE"}
        try:
            guard()
            assert shutil.disk_usage(output_root).free >= 3 * 1024**3
            command = [
                sys.executable,
                "-m",
                "navigation.covariance_development",
                "--case",
                t["id"],
                "--output-root",
                str(destination),
            ]
            record["command"] = command
            with (destination / "process.log").open("x") as stream:
                child = subprocess.run(
                    command,
                    cwd=ROOT,
                    stdout=stream,
                    stderr=subprocess.STDOUT,
                    timeout=3600,
                    check=False,
                )
            record["exit_code"] = child.returncode
            paths = list(destination.glob("noise-case-*/result.json"))
            assert len(paths) == 1
            result = json.loads(paths[0].read_text())
            path = Path(result["manifest"])
            physical = json.loads(path.read_text())
            record.update(
                result_path=str(paths[0]),
                physical_manifest=str(path),
                flight_status=physical["status"],
                reason=physical["reason"],
                state_sha256=physical["state_sha256"],
            )
            assert physical["source"]["source_sha256"] == source["source_sha256"]
            assert child.returncode == (0 if physical["status"] == "COMPLETED" else 1)
            record["noise_audit"] = noise_audit(path, t["id"], matching=True)
            record["startup_audit"] = startup_audit(path)
            if "observed" in t["id"]:
                record["bootstrap_audit"] = proof_audit(path)
            record["noise_trace_sha256"] = hashlib.sha256(
                path.with_name("measurement-noise.jsonl").read_bytes()
            ).hexdigest()
            baseline = baselines[t["base_takeoff_task_id"]]
            record["baseline_manifest"] = baseline["physical_manifest"]
            if t["expectation"] == "DIGEST_IDENTICAL":
                assert physical["status"] == "COMPLETED"
                assert record["state_sha256"] == baseline["state_sha256"]
                assert record["noise_trace_sha256"] == baseline["noise_trace_sha256"]
                record["baseline_identical"] = True
            record["interpretation"] = (
                "FULL_FLIGHT_PASS"
                if physical["status"] == "COMPLETED"
                else "CHARACTERIZED_FAILURE_NOT_FLIGHT_ACCEPTANCE"
            )
            guard()
            record["status"] = "PASS"
        except Exception as error:
            record.update(error=repr(error), traceback=traceback.format_exc())
        with lock:
            m["results"].append(record)
            save()
            print(
                json.dumps(
                    {
                        "finished": len(m["results"]),
                        "total": len(spec["tasks"]),
                        "task": t["id"],
                        "flight": record.get("flight_status"),
                        "status": record["status"],
                        "error": record.get("error"),
                    }
                ),
                flush=True,
            )

    save()
    print(json.dumps({"campaign": str(folder)}), flush=True)
    with ThreadPoolExecutor(max_workers=2) as pool:
        for future in as_completed([pool.submit(job, t) for t in spec["tasks"]]):
            future.result()
    by_id = {r["task"]["id"]: r for r in m["results"]}
    for r in m["results"]:
        if r["task"]["role"] == "repeat":
            primary = by_id[r["task"]["repeat_of"]]
            r["repeat_identical"] = all(
                r.get(k) == primary.get(k) and r.get(k) is not None
                for k in ("state_sha256", "noise_trace_sha256", "flight_status", "reason")
            )
    guard()
    passed = all(r["status"] == "PASS" and r.get("repeat_identical", True) for r in m["results"])
    m["status"] = (
        "COMPLETED_COVARIANCE_CHARACTERIZATION" if passed else "FAILED_COVARIANCE_EVIDENCE"
    )
    m["summary"] = {
        "finished": len(m["results"]),
        "evidence_passed": sum(r["status"] == "PASS" for r in m["results"]),
        "primary_completed": sum(
            r["task"]["role"] == "primary" and r.get("flight_status") == "COMPLETED"
            for r in m["results"]
        ),
        "characterized_failed_flights": sum(
            r.get("flight_status") == "FAILED" for r in m["results"]
        ),
        "full_flights_completed": sum(r.get("flight_status") == "COMPLETED" for r in m["results"]),
        "repeat_identical": sum(r.get("repeat_identical", False) for r in m["results"]),
    }
    save()
    print(
        json.dumps({"status": m["status"], "manifest": str(manifest), "summary": m["summary"]}),
        flush=True,
    )
    return m


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    if run(args.output_root)["status"] != "COMPLETED_COVARIANCE_CHARACTERIZATION":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
