"""Run all frozen held-out tasks once; never discard or replace an unsuccessful task."""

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

from navigation.acceptance import GROUPS, ROOT, SPEC
from tools.accept_observed_map import numerical
from tools.audit_acceptance import audit
from visualization.journal import source_snapshot


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def closure(files):
    numerical_names = numerical(files)
    return {
        k: v
        for k, v in files.items()
        if k in numerical_names
        or k.startswith("configs/")
        or (
            k.startswith("unity/QuadControlViewer/Assets/")
            and Path(k).suffix in {".cs", ".shader", ".bytes", ".uxml", ".uss", ".tss"}
        )
        or k
        in {
            "tools/accept_independent.py",
            "tools/audit_acceptance.py",
            "tools/accept_viewer.py",
            "tools/audit_mission.py",
            "tools/audit_observed_run.py",
        }
    }


def plan_tasks(catalog):
    identities = {(r["group"], r["index"]): r["id"] for r in catalog["cases"]}
    tasks = [
        {"role": "primary", "case_id": identities[(g, i)], "group": g}
        for i in range(1, 21)
        for g in GROUPS
    ]
    tasks += [
        {
            "role": "repeat",
            "case_id": name,
            "group": next(r["group"] for r in catalog["cases"] if r["id"] == name),
        }
        for name in catalog["repeat_case_ids"]
    ]
    return tasks


def summarize(tasks, results):
    groups = {}
    for g in GROUPS:
        primary = [r for r in results if r["task"]["role"] == "primary" and r["task"]["group"] == g]
        groups[g] = {
            "declared": 20,
            "finished": len(primary),
            "passed": sum(r["status"] == "PASS" for r in primary),
            "failed": sum(r["status"] != "PASS" for r in primary),
        }
    return {
        "groups": groups,
        "primary_finished": sum(v["finished"] for v in groups.values()),
        "primary_passed": sum(v["passed"] for v in groups.values()),
        "repeat_finished": sum(r["task"]["role"] == "repeat" for r in results),
        "tasks_declared": len(tasks),
    }


def worker(output, task, timeout, module_name="navigation.acceptance"):
    folder = output / "tasks" / (task["role"] + "-" + task["case_id"])
    folder.mkdir(parents=True)
    command = [
        sys.executable,
        "-m",
        module_name,
        "--case",
        task["case_id"],
        "--output-root",
        str(folder),
    ]
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = subprocess.SW_HIDE
    began = time.time()
    with (folder / "process.log").open("w") as log:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, startupinfo=startup)
        (folder / "process.json").write_text(
            json.dumps({"pid": child.pid, "command": command, "started_unix_s": began}, indent=2)
        )
        try:
            code = child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
            code = 124
    durable = {"exit_code": code, "elapsed_wall_s": time.time() - began}
    (folder / "process-result.json").write_text(json.dumps(durable, indent=2))
    paths = list(folder.glob("case-*/result.json"))
    result = (
        json.loads(paths[0].read_text())
        if len(paths) == 1
        else {"status": "ERROR", "reason": "No unique durable child result"}
    )
    return {"task": task, "child": durable, "result": result, "folder": str(folder)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--version", choices=("v1", "v2"), default="v1")
    parser.add_argument("--output-root", type=Path)
    args = parser.parse_args()
    selected_spec = SPEC
    module_name = "navigation.acceptance"
    if args.version == "v2":
        from navigation.acceptance_v2 import SPEC as selected_spec

        module_name = "navigation.acceptance_v2"
    catalog = json.loads(selected_spec.read_text())
    if args.resume:
        output = args.resume.resolve()
        report = json.loads((output / "manifest.json").read_text())
        assert report["status"] in {"RUNNING", "INCOMPLETE"}
        assert report["catalog_sha256"] == sha(selected_spec)
        assert report.get("catalog_version", "v1") == args.version
    else:
        output_root = args.output_root or ROOT / "results/autonomy/phase7"
        output = output_root / (f"campaign-{args.version}-" + uuid.uuid4().hex)
        output.mkdir(parents=True, exist_ok=False)
        test_names = {
            "test_free_volume.py",
            "test_observed_mapping.py",
            "test_mission_safety.py",
            "test_dynamic_scene_replay.py",
            "test_known_map_geometry_planning.py",
            "test_patrol_audit.py",
        }
        tests = {
            p.relative_to(ROOT).as_posix(): sha(p)
            for p in (ROOT / "tests/unit").glob("test_*.py")
            if p.name.startswith("test_phase7") or p.name in test_names
        }
        with zipfile.ZipFile(output / "targeted-tests.zip", "x", zipfile.ZIP_DEFLATED) as z:
            for name in tests:
                z.write(ROOT / name, name)
        report = {
            "status": "RUNNING",
            "scope": "FROZEN_PHASE7_HELD_OUT_ACCEPTANCE",
            "catalog_version": args.version,
            "catalog": catalog,
            "catalog_sha256": sha(selected_spec),
            "source": source_snapshot(ROOT, output / "source.zip"),
            "test_sha256": tests,
            "tasks": plan_tasks(catalog),
            "results": [],
        }
    baseline = closure(report["source"]["source_sha256"])

    def guard():
        assert sha(selected_spec) == report["catalog_sha256"]
        assert all(sha(ROOT / k) == v for k, v in {**baseline, **report["test_sha256"]}.items())

    def save():
        report["summary"] = summarize(report["tasks"], report["results"])
        temporary = output / "manifest.tmp"
        temporary.write_text(json.dumps(report, indent=2))
        temporary.replace(output / "manifest.json")

    guard()
    save()
    print(
        json.dumps({"campaign": str(output), "catalog_sha256": report["catalog_sha256"]}),
        flush=True,
    )
    finished = {(r["task"]["role"], r["task"]["case_id"]) for r in report["results"]}
    pending = [t for t in report["tasks"] if (t["role"], t["case_id"]) not in finished]
    # A started task without a completed parent result is never silently rerun.
    for task in pending:
        folder = output / "tasks" / (task["role"] + "-" + task["case_id"])
        if folder.exists():
            raise RuntimeError(
                "Started but unadjudicated task needs explicit recovery: " + str(folder)
            )
    invalid = None
    try:
        with ThreadPoolExecutor(max_workers=catalog["execution"]["maximum_workers"]) as pool:
            active = {}
            while pending or active:
                while pending and len(active) < catalog["execution"]["maximum_workers"]:
                    # Diagnostic repeats start only after all primary tasks are adjudicated.
                    if pending[0]["role"] == "repeat" and any(
                        t["role"] == "primary" for t in active.values()
                    ):
                        break
                    if (
                        shutil.disk_usage(output).free
                        < catalog["execution"]["minimum_free_disk_bytes"]
                    ):
                        invalid = "INSUFFICIENT_FREE_DISK_TO_START_NEXT_TASK"
                        pending = []
                        break
                    guard()
                    task = pending.pop(0)
                    future = pool.submit(
                        worker, output, task, catalog["execution"]["child_timeout_s"], module_name
                    )
                    active[future] = task
                if not active:
                    break
                completed, _ = wait(active, timeout=30, return_when=FIRST_COMPLETED)
                for future in completed:
                    task = active.pop(future)
                    item = future.result()
                    item["status"] = "FAILED"
                    try:
                        guard()
                        assert item["child"]["exit_code"] == 0
                        result = item["result"]
                        assert result["status"] == "COMPLETED"
                        p = Path(result["physical_manifest"])
                        m = json.loads(p.read_text())
                        assert closure(m["source"]["source_sha256"]) == baseline
                        case_manifest = json.loads(Path(result["case_manifest"]).read_text())
                        assert closure(case_manifest["source"]["source_sha256"]) == baseline
                        item["audit"] = audit(p, task["case_id"], catalog_version=args.version)
                        item["state_sha256"] = m["state_sha256"]
                        if task["role"] == "repeat":
                            original = next(
                                r
                                for r in report["results"]
                                if r["task"] == {**task, "role": "primary"}
                            )
                            assert item["state_sha256"] == original.get("state_sha256")
                            item["bit_identical_repeat"] = True
                        item["status"] = "PASS"
                    except BaseException as error:
                        item["failure"] = repr(error)
                    report["results"].append(item)
                    save()
                    print(
                        json.dumps(
                            {
                                "role": task["role"],
                                "case": task["case_id"],
                                "status": item["status"],
                                "summary": report["summary"],
                            }
                        ),
                        flush=True,
                    )
        guard()
        complete = len(report["results"]) == 84
        report["status"] = (
            "PASS"
            if complete and all(r["status"] == "PASS" for r in report["results"])
            else "FAILED"
            if complete
            else "INCOMPLETE"
        )
        if invalid:
            report["incomplete_reason"] = invalid
    except BaseException as error:
        report.update(status="INVALID", reason=repr(error))
        raise
    finally:
        save()
    print(
        json.dumps(
            {"status": report["status"], "campaign": str(output), "summary": report["summary"]}
        ),
        flush=True,
    )
    if report["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
