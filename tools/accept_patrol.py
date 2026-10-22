"""Two fresh Level 4 patrols, frozen source closure and independent replay audits."""

import hashlib
import json
import subprocess
import sys
import uuid
import zipfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from navigation.patrol import ROOT, SPEC, configuration
from tools.accept_observed_map import numerical
from tools.audit_patrol import audit
from visualization.journal import source_snapshot


def closure(files):
    numerical_names = numerical(files)
    return {
        name: sha
        for name, sha in files.items()
        if name in numerical_names
        or name.startswith("configs/")
        or (
            name.startswith("unity/QuadControlViewer/Assets/")
            and Path(name).suffix in {".cs", ".shader", ".uxml", ".uss", ".tss", ".bytes"}
        )
        or name in {"tools/accept_patrol.py", "tools/audit_patrol.py", "tools/accept_viewer.py"}
    }


def main():
    spec, protocol, _case = configuration()
    output = ROOT / "results/autonomy/forest_level4" / ("acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True)
    tests = {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (ROOT / "tests/unit").glob("test_forest_level*.py")
    }
    tests.update(
        {
            p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in [
                ROOT / "tests/unit/test_mission_safety.py",
                ROOT / "tests/unit/test_observed_mapping.py",
                ROOT / "tests/unit/test_dynamic_scene_replay.py",
            ]
        }
    )
    with zipfile.ZipFile(output / "targeted-tests.zip", "x", zipfile.ZIP_DEFLATED) as z:
        for name in tests:
            z.write(ROOT / name, name)
    report = {
        "status": "RUNNING",
        "scope": "LEVEL4_DEVELOPMENT_NOT_PHASE7",
        "spec": spec,
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "test_sha256": tests,
        "flights": [],
    }
    baseline = closure(report["source"]["source_sha256"])
    print(json.dumps({"evidence": str(output)}), flush=True)

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2))

    def worker(estimated):
        folder = output / ("estimated" if estimated else "truth")
        folder.mkdir()
        command = [sys.executable, "-m", "navigation.patrol", "--output-root", str(folder)]
        if estimated:
            command.append("--estimated")
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = subprocess.SW_HIDE
        with (folder / "process.log").open("w") as log:
            child = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, startupinfo=startup
            )
            (folder / "process.json").write_text(json.dumps({"pid": child.pid, "command": command}))
            try:
                code = child.wait(timeout=3600)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
        paths = list(folder.glob("patrol-case-*/result.json"))
        assert len(paths) == 1, (code, folder)
        result = json.loads(paths[0].read_text())
        result["child_exit_code"] = code
        return result

    save()
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(worker, arm) for arm in (False, True)]
            for future in as_completed(futures):
                result = future.result()
                p = Path(result["manifest"])
                m = json.loads(p.read_text())
                assert closure(m["source"]["source_sha256"]) == baseline
                assert (
                    m["mission_protocol"] == protocol
                    and result["spec_sha256"] == report["spec_sha256"]
                )
                assert result["child_exit_code"] == 0 and result["status"] == "COMPLETED", result
                result["audit"] = audit(p)
                nav = m["observed_navigation"]
                assert nav["local_plans"] >= spec["gates"]["minimum_local_plans"]
                assert nav["map_revisions"] >= spec["gates"]["minimum_map_revisions"]
                with p.with_name("scenes.jsonl").open() as f:
                    last = None
                    for line in f:
                        last = json.loads(line)
                assert hashlib.sha256(last["json"].encode()).hexdigest() == last["sha256"]
                scene = json.loads(last["json"])
                assert scene["obstacles"] == spec["obstacles"]
                assert scene["forest"]["spec_sha256"] == report["spec_sha256"]
                assert scene["patrol"]["phase"] == "COMPLETE"
                assert scene["patrol"]["inspections_completed"] == 3
                report["flights"].append(result)
                save()
                print(json.dumps({"arm": result["feedback_source"], "status": "PASS"}), flush=True)
        assert len(report["flights"]) == 2
        assert all(
            hashlib.sha256((ROOT / k).read_bytes()).hexdigest() == v
            for k, v in {**baseline, **tests}.items()
        )
        report["status"] = "PASS"
    except BaseException as error:
        report.update(status="FAILED", reason=repr(error))
        raise
    finally:
        save()
    print(
        json.dumps({"status": report["status"], "manifest": str(output / "manifest.json")}),
        flush=True,
    )


if __name__ == "__main__":
    main()
