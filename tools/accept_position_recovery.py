"""Run the predeclared position-recovery cases and preserve each flight and audit."""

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

from navigation.recovery_development import ROOT, SPEC


def files_to_freeze():
    files = []
    for name in ("controllers", "core", "estimation", "navigation", "simulation", "visualization"):
        files.extend((ROOT / name).rglob("*.py"))
    files.extend((ROOT / "configs").rglob("*.json"))
    files.extend((ROOT / "configs").rglob("*.yaml"))
    files.extend(
        [
            SPEC,
            ROOT / "docs/navigation/position_recovery_protocol.md",
            ROOT / "tools/audit_position_recovery.py",
        ROOT / "tools/accept_position_recovery.py",
            ROOT / "tests/unit/test_position_recovery.py",
        ROOT / "pyproject.toml",
        ROOT / "requirements-autonomy.lock.txt",
        ]
    )
    return sorted(set(files))


def hashes(files):
    return {
        path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in files
    }


def run_one(task, folder, baseline_root):
    case_dir = folder / task["id"]
    case_dir.mkdir()
    with (case_dir / "run.log").open("x", encoding="utf-8") as log:
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "navigation.recovery_development",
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
    results = list(case_dir.glob("recovery-case-*/result.json"))
    if completed.returncode != 0 or len(results) != 1:
        return {
            "case_id": task["id"],
            "audit_status": "RUN_FAILED",
            "returncode": completed.returncode,
            "result_files": list(map(str, results)),
        }
    result = json.loads(results[0].read_text(encoding="utf-8"))
    baselines = list((baseline_root / task["base_delayed_case"]).rglob("manifest.json"))
    if len(baselines) != 1:
        return {
            "case_id": task["id"],
            "audit_status": "BASELINE_MISSING",
            "result": str(results[0]),
            "baseline_count": len(baselines),
        }
    target = case_dir / "independent-audit.json"
    with (case_dir / "audit.log").open("x", encoding="utf-8") as log:
        verified = subprocess.run(
            [
                sys.executable,
                "-m",
                "tools.audit_position_recovery",
                result["manifest"],
                str(baselines[0]),
                str(target),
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
        "baseline": str(baselines[0]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--baseline-root", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4:
        raise ValueError("Use one to four workers")
    folder = args.output_root / ("campaign-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    tasks = json.loads(SPEC.read_text(encoding="utf-8"))["tasks"]
    frozen = files_to_freeze()
    source_hashes = hashes(frozen)
    with zipfile.ZipFile(folder / "source.zip", "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in frozen:
            archive.write(path, path.relative_to(ROOT).as_posix())
    manifest_path = folder / "manifest.json"
    manifest = {
        "status": "RUNNING",
        "started_unix_s": time.time(),
        "protocol": str(SPEC),
        "source_sha256": source_hashes,
        "source_archive": str(folder / "source.zip"),
        "tasks": tasks,
        "results": [],
        "baseline_root": str(args.baseline_root),
    }

    def save():
        temp = manifest_path.with_suffix(".tmp")
        temp.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        temp.replace(manifest_path)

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
    manifest["source_unchanged"] = hashes(frozen) == source_hashes
    passed = all(row["audit_status"] == "PASS" for row in manifest["results"])
    audits = {
        row["case_id"]: json.loads(Path(row["audit"]).read_text(encoding="utf-8"))
        for row in manifest["results"]
        if row.get("audit")
    }
    repeat_ok = (
        "backup_stop_seed1" in audits
        and "backup_stop_seed1_repeat" in audits
        and audits["backup_stop_seed1"]["full_state_sha256"]
        == audits["backup_stop_seed1_repeat"]["full_state_sha256"]
    )
    manifest["repeat_identical"] = repeat_ok
    manifest["status"] = (
        "PASS" if passed and repeat_ok and manifest["source_unchanged"] else "FAILED"
    )
    manifest["finished_unix_s"] = time.time()
    save()
    print(
        json.dumps(
            {
                "campaign": str(manifest_path),
                "status": manifest["status"],
                "repeat_identical": repeat_ok,
            }
        ),
        flush=True,
    )
    if manifest["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
