"""Fresh full flights on the 14 V1 failures plus two prior passes. Development only."""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import time
import uuid
import zipfile
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from pathlib import Path

from navigation.certificate_development import SPEC, run
from navigation.unknown import ROOT
from tools.accept_independent import closure
from tools.audit_acceptance import audit
from visualization.journal import source_snapshot


def protected(files):
    selected = closure(files)
    selected.update(
        {
            k: v
            for k, v in files.items()
            if k
            in {
                "tools/audit_mission.py",
                "tools/audit_observed_run.py",
                "tools/accept_certificate_development.py",
                "tests/unit/test_free_volume.py",
            }
        }
    )
    return selected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--single-case")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.single_case:
        args.output.mkdir(parents=True, exist_ok=False)
        result = run(args.single_case, args.output / "flight")
        (args.output / "run-result.json").write_text(json.dumps(result, indent=2))
        if result["status"] != "COMPLETED":
            raise SystemExit(1)
        return
    output = args.output / ("full-regression-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    spec = json.loads(SPEC.read_text())
    report = {
        "status": "RUNNING",
        "scope": spec["status"],
        "case_ids": spec["regression_case_ids"],
        "source": source_snapshot(ROOT, output / "source.zip"),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "results": [],
    }
    baseline = protected(report["source"]["source_sha256"])
    test_names = [
        "tests/unit/test_free_volume.py",
        "tests/unit/test_observed_mapping.py",
        "tests/unit/test_mission_safety.py",
        "tests/unit/test_phase7_acceptance.py",
        "tests/unit/test_dynamic_scene_replay.py",
        "tests/unit/test_known_map_geometry_planning.py",
        "tests/unit/test_patrol_audit.py",
    ]
    report["test_sha256"] = {
        n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest() for n in test_names
    }
    with zipfile.ZipFile(output / "tests.zip", "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for n in test_names:
            archive.writestr(n, (ROOT / n).read_bytes())

    def guard():
        changed = [
            n
            for n, sha in baseline.items()
            if not (ROOT / n).exists() or hashlib.sha256((ROOT / n).read_bytes()).hexdigest() != sha
        ]
        changed += [
            n
            for n, sha in report["test_sha256"].items()
            if hashlib.sha256((ROOT / n).read_bytes()).hexdigest() != sha
        ]
        if changed:
            raise ValueError("Frozen development source changed: " + str(changed))

    def save():
        report["finished"] = len(report["results"])
        report["passed"] = sum(r["status"] == "PASS" for r in report["results"])
        temporary = output / "manifest.tmp"
        temporary.write_text(json.dumps(report, indent=2))
        temporary.replace(output / "manifest.json")

    def worker(case_id):
        folder = output / case_id
        command = [
            sys.executable,
            "-m",
            "tools.accept_certificate_development",
            "--single-case",
            case_id,
            "--output",
            str(folder),
        ]
        began = time.time()
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = subprocess.SW_HIDE
        with (output / (case_id + ".log")).open("w", encoding="utf-8") as log:
            process = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT, startupinfo=startup
            )
            (output / (case_id + "-process.json")).write_text(
                json.dumps(
                    {"pid": process.pid, "command": command, "started_unix_s": began}, indent=2
                )
            )
            try:
                code = process.wait(timeout=3600)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                code = -1
        record = {
            "case_id": case_id,
            "status": "FAILED",
            "exit_code": code,
            "elapsed_wall_s": time.time() - began,
        }
        if (folder / "run-result.json").exists():
            record["result"] = json.loads((folder / "run-result.json").read_text())
        (output / (case_id + "-process-result.json")).write_text(json.dumps(record, indent=2))
        return record

    save()
    print(json.dumps({"evidence": str(output)}), flush=True)
    pending = iter(report["case_ids"])
    stop_new = False
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        active = {}
        while True:
            while not stop_new and len(active) < args.workers:
                case = next(pending, None)
                if case is None:
                    break
                guard()
                if shutil.disk_usage(output).free < 3 * 1024**3:
                    report["resource_stop"] = "LESS_THAN_3_GIB_FREE"
                    stop_new = True
                    break
                active[pool.submit(worker, case)] = case
            if not active:
                break
            completed, _ = wait(active, return_when=FIRST_COMPLETED)
            for future in completed:
                active.pop(future)
                record = future.result()
                try:
                    guard()
                    assert record["exit_code"] == 0, record.get("result")
                    path = Path(record["result"]["manifest"])
                    m = json.loads(path.read_text())
                    assert protected(m["source"]["source_sha256"]) == baseline
                    record["audit"] = audit(path, record["case_id"], certificate_development=True)
                    record["status"] = "PASS"
                except Exception as error:
                    record["failure"] = repr(error)
                    stop_new = True
                report["results"].append(record)
                save()
                print(
                    json.dumps(
                        {
                            "case": record["case_id"],
                            "status": record["status"],
                            "finished": report["finished"],
                            "passed": report["passed"],
                            "failure": record.get("failure"),
                        }
                    ),
                    flush=True,
                )
    report["status"] = "PASS" if report["passed"] == len(report["case_ids"]) else "FAILED"
    guard()
    save()
    if report["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
