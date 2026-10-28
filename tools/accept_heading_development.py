"""Freeze and execute heading noise and fixed-bias development."""

import argparse
import concurrent.futures
import hashlib
import json
import subprocess
import sys
import time
import uuid
import zipfile
from pathlib import Path

from navigation.heading_development import ROOT, SPEC, configuration


def frozen_files():
    paths = []
    for name in ("controllers", "core", "estimation", "navigation", "simulation", "visualization"):
        paths.extend((ROOT / name).rglob("*.py"))
    paths.extend((ROOT / "configs").rglob("*.json"))
    paths.extend((ROOT / "configs").rglob("*.yaml"))
    paths.extend(
        ROOT / name
        for name in [
            "docs/navigation/recovery_landing_protocol.md",
            "docs/navigation/recovery_holdout_protocol.md",
            "docs/navigation/recovery_revision_protocol.md",
            "docs/navigation/recovery_independent_protocol.md",
            "docs/navigation/heading_development_protocol.md",
            "tools/accept_heading_development.py",
            "tools/audit_heading_development.py",
            "tests/unit/test_heading_perturbation.py",
            "tools/accept_recovery_independent.py",
            "tools/audit_recovery_independent.py",
            "tests/unit/test_recovery_independent.py",
            "tools/accept_recovery_revision.py",
            "tools/audit_recovery_revision.py",
            "tests/unit/test_recovery_revision.py",
            "tools/accept_recovery_holdout.py",
            "tools/audit_recovery_holdout.py",
            "tests/unit/test_recovery_holdout.py",
            "tools/accept_recovery_landing.py",
            "tools/audit_recovery_landing.py",
            "tools/audit_position_recovery.py",
            "tests/unit/test_recovery_landing.py",
            "pyproject.toml",
            "requirements-autonomy.lock.txt",
        ]
    )
    return sorted(set(paths))


def hashes(paths):
    return {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths
    }


def run_one(task, folder, baseline_root):
    case_dir = folder / task["id"]
    case_dir.mkdir()
    with (case_dir / "run.log").open("x", encoding="utf-8") as log:
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "navigation.heading_development",
                "--case",
                task["id"],
                "--output-root",
                str(case_dir),
            ],
            cwd=ROOT,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=7200,
            check=False,
        )
    results = list(case_dir.glob("heading-case-*/result.json"))
    if completed.returncode != 0 or len(results) != 1:
        return {
            "case_id": task["id"],
            "audit_status": "RUN_FAILED",
            "returncode": completed.returncode,
            "result_files": list(map(str, results)),
        }
    result = json.loads(results[0].read_text(encoding="utf-8"))
    target = case_dir / "independent-audit.json"
    with (case_dir / "audit.log").open("x", encoding="utf-8") as log:
        verified = subprocess.run(
            [
                sys.executable,
                "-m",
                "tools.audit_heading_development",
                result["manifest"],
                str(target),
                "--baseline-root",
                str(baseline_root),
            ],
            cwd=ROOT,
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=1800,
            check=False,
        )
    return {
        "case_id": task["id"],
        "audit_status": "PASS" if verified.returncode == 0 else "FAIL",
        "audit_returncode": verified.returncode,
        "result": str(results[0]),
        "flight_manifest": result["manifest"],
        "audit": str(target) if target.exists() else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--baseline-root", type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4:
        raise ValueError("Use one to four workers")
    tasks = json.loads(SPEC.read_text(encoding="utf-8"))["tasks"]
    for task in tasks:
        configuration(task["id"])
    folder = args.output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    frozen = frozen_files()
    before = hashes(frozen)
    with zipfile.ZipFile(folder / "source.zip", "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in frozen:
            archive.write(path, path.relative_to(ROOT).as_posix())
    manifest_path = folder / "manifest.json"
    manifest = {
        "status": "RUNNING",
        "started_unix_s": time.time(),
        "protocol": str(SPEC),
        "source_sha256": before,
        "source_archive": str(folder / "source.zip"),
        "tasks": tasks,
        "results": [],
    }

    def save():
        temporary = manifest_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        temporary.replace(manifest_path)

    save()
    print(json.dumps({"campaign": str(manifest_path), "status": "RUNNING"}), flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(run_one, task, folder, args.baseline_root): task for task in tasks}
        for future in concurrent.futures.as_completed(futures):
            task = futures[future]
            try:
                result = future.result()
            except Exception as error:
                result = {
                    "case_id": task["id"],
                    "audit_status": "EXECUTION_ERROR",
                    "error": repr(error),
                }
            manifest["results"].append(result)
            save()
            print(json.dumps(result), flush=True)
    manifest["source_unchanged"] = hashes(frozen) == before
    passed = len(manifest["results"]) == len(tasks) and all(
        row["audit_status"] == "PASS" for row in manifest["results"]
    )
    raw = {
        row["case_id"]: json.loads(Path(row["flight_manifest"]).read_text(encoding="utf-8"))
        for row in manifest["results"]
        if row.get("flight_manifest")
    }
    repeated = all(
        task["id"] in raw
        and task["repeat_of"] in raw
        and raw[task["id"]]["state_sha256"] == raw[task["repeat_of"]]["state_sha256"]
        for task in tasks
        if "repeat_of" in task
    ) and any("repeat_of" in task for task in tasks)
    manifest["repeat_identical"] = repeated
    manifest["status"] = (
        "PASS" if passed and repeated and manifest["source_unchanged"] else "FAILED"
    )
    manifest["finished_unix_s"] = time.time()
    save()
    print(
        json.dumps(
            {
                "campaign": str(manifest_path),
                "status": manifest["status"],
                "repeat_identical": repeated,
            }
        ),
        flush=True,
    )
    if manifest["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
