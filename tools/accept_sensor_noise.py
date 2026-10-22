"""Run the 12 frozen noise characterizations, with independent packet/physics audits."""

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

from navigation.forest import ROOT
from navigation.noise_development import SPEC
from tools.audit_noise import audit
from visualization.journal import source_snapshot

TESTS = (
    "tests/unit/test_measurement_noise.py",
    "tests/unit/test_aided_inertial_navigation.py",
    "tests/unit/test_navigation_imu_quadrature.py",
    "tests/unit/test_phase7_v2_acceptance.py",
    "tests/unit/test_mission_safety.py",
    "tests/unit/test_observed_mapping.py",
)


def run(output_root):
    folder = output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    spec = json.loads(SPEC.read_text())
    snapshot = source_snapshot(ROOT, folder / "source.zip")
    tests = {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in TESTS}
    for p in TESTS:
        target = folder / "tests" / p
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / p, target)
    index = json.loads((ROOT / "results/autonomy/phase7_v2_acceptance.json").read_text())
    old = json.loads(Path(index["campaign"]).read_text())
    baselines = {r["task"]["case_id"]: r for r in old["results"] if r["task"]["role"] == "primary"}
    m = {
        "status": "RUNNING",
        "protocol": spec,
        "protocol_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "source": snapshot,
        "tests_sha256": tests,
        "results": [],
        "baseline_campaign": index["campaign"],
        "unity_preselected_case": "noise_observed_low",
        "baseline_campaign_sha256": hashlib.sha256(
            Path(index["campaign"]).read_bytes()
        ).hexdigest(),
    }
    manifest = folder / "manifest.json"
    lock = threading.Lock()

    def save():
        temp = manifest.with_suffix(".tmp")
        temp.write_text(json.dumps(m, indent=2))
        temp.replace(manifest)

    def guard():
        for p, expected in {**snapshot["source_sha256"], **tests}.items():
            if hashlib.sha256((ROOT / p).read_bytes()).hexdigest() != expected:
                raise ValueError(f"Frozen source changed: {p}")

    def job(task):
        destination = folder / "tasks" / task["id"]
        destination.mkdir(parents=True, exist_ok=False)
        command = [
            sys.executable,
            "-m",
            "navigation.noise_development",
            "--case",
            task["id"],
            "--output-root",
            str(destination),
        ]
        record = {"task": task, "command": command, "evidence_status": "FAILED"}
        try:
            guard()
            if shutil.disk_usage(output_root).free < 3 * 1024**3:
                raise OSError("Insufficient free space for new noise task")
            with (destination / "process.log").open("x") as log:
                process = subprocess.run(
                    command,
                    cwd=ROOT,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    timeout=3600,
                    check=False,
                )
            record["exit_code"] = process.returncode
            results = list(destination.glob("noise-case-*/result.json"))
            assert len(results) == 1
            result = json.loads(results[0].read_text())
            record.update(
                result_path=str(results[0]),
                flight_status=result["status"],
                reason=result.get("reason", ""),
                physical_manifest=result.get("manifest"),
            )
            path = Path(result["manifest"])
            physical = json.loads(path.read_text())
            assert physical["source"]["source_sha256"] == snapshot["source_sha256"]
            assert process.returncode == (0 if result["status"] == "COMPLETED" else 1)
            record["audit"] = audit(path, task["id"])
            record["state_sha256"] = physical["state_sha256"]
            record["noise_trace_sha256"] = hashlib.sha256(
                path.with_name("measurement-noise.jsonl").read_bytes()
            ).hexdigest()
            if task["profile"] == "zero":
                previous = Path(baselines[task["base_case_id"]]["result"]["physical_manifest"])
                record["baseline_manifest"] = str(previous)
                record["baseline_manifest_sha256"] = hashlib.sha256(
                    previous.read_bytes()
                ).hexdigest()
                record["baseline_state_identical"] = (
                    json.loads(previous.read_text())["state_sha256"] == physical["state_sha256"]
                )
                assert record["baseline_state_identical"]
            guard()
            record["evidence_status"] = "PASS"
        except Exception as error:
            record.update(evidence_error=repr(error), traceback=traceback.format_exc())
        with lock:
            m["results"].append(record)
            save()
            print(
                json.dumps(
                    {
                        "finished": len(m["results"]),
                        "total": len(spec["tasks"]),
                        "task": task["id"],
                        "flight": record.get("flight_status"),
                        "evidence": record["evidence_status"],
                        "error": record.get("evidence_error"),
                    }
                ),
                flush=True,
            )
        return record

    save()
    print(json.dumps({"campaign": str(folder)}), flush=True)
    with ThreadPoolExecutor(max_workers=2) as pool:
        for future in as_completed([pool.submit(job, t) for t in spec["tasks"]]):
            future.result()
    by_id = {r["task"]["id"]: r for r in m["results"]}
    for r in m["results"]:
        if r["task"]["role"] == "repeat":
            primary = by_id[r["task"]["repeat_of"]]
            r["deterministic_repeat"] = all(
                r.get(k) is not None and r.get(k) == primary.get(k)
                for k in ("state_sha256", "noise_trace_sha256", "flight_status", "reason")
            )
    guard()
    success = all(r["evidence_status"] == "PASS" for r in m["results"]) and all(
        r.get("deterministic_repeat", True) for r in m["results"]
    )
    m["status"] = "DEVELOPMENT_CHARACTERIZED" if success else "EVIDENCE_FAILED"
    m["summary"] = {
        "attempted": len(m["results"]),
        "primary_completed": sum(
            r["task"]["role"] == "primary" and r.get("flight_status") == "COMPLETED"
            for r in m["results"]
        ),
        "primary_declared": 10,
        "evidence_passed": sum(r["evidence_status"] == "PASS" for r in m["results"]),
        "repeat_passed": sum(r.get("deterministic_repeat", False) for r in m["results"]),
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
    if run(args.output_root)["status"] != "DEVELOPMENT_CHARACTERIZED":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
