"""Frozen Level 3 six-flight gate; expected safe rejection is distinct from completion."""

import hashlib
import json
import math
import subprocess
import sys
import uuid
from concurrent.futures import ThreadPoolExecutor, as_completed
from itertools import pairwise
from pathlib import Path

import numpy as np

from navigation.forest import ROOT
from navigation.forest_challenge import SPEC, catalogue, configuration
from tools.accept_observed_map import numerical
from tools.audit_mission import audit
from visualization.journal import source_snapshot


def path_features(points, gates):
    positive_then_negative = any(
        p[1] >= gates.get("positive_y_before_negative_y_m", math.inf)
        and any(q[1] <= -gates["positive_y_before_negative_y_m"] for q in points[i + 1 :])
        for i, p in enumerate(points)
    )
    entry_then_retreat = any(
        p[0] >= gates.get("entry_min_x_m", math.inf)
        and abs(p[1]) <= 0.5
        and any(q[0] <= gates["retreat_max_x_m"] for q in points[i + 1 :])
        for i, p in enumerate(points)
    )
    directions = np.diff(np.array(points), axis=0)
    directions = [d / np.linalg.norm(d) for d in directions if np.linalg.norm(d) > 1e-10]
    turns = sum(float(np.dot(a, b)) < math.cos(math.radians(30)) for a, b in pairwise(directions))
    return {
        "positive_then_negative_y": positive_then_negative,
        "entered_then_retreated": entry_then_retreat,
        "heading_changes_over_30_deg": turns,
    }


def check_flight(result):
    spec, protocol, _case = configuration(result["case_id"])
    path = Path(result["manifest"])
    m = json.loads(path.read_text())
    assert m["mission_protocol"] == protocol
    assert result["child_exit_code"] == 0
    assert result["status"] == spec["expected_terminal"]
    verification = audit(path)
    with (path.parent / "scenes.jsonl").open() as stream:
        last = None
        for line in stream:
            last = json.loads(line)
    assert hashlib.sha256(last["json"].encode()).hexdigest() == last["sha256"]
    scene = json.loads(last["json"])
    assert scene["obstacles"] == spec["obstacles"]
    assert scene["forest"]["tree_count"] == len(spec["trees"])
    assert scene["forest"]["geometry_sha256"] == spec["geometry_sha256"]
    assert scene["forest"]["spec_sha256"] == protocol["forest_spec_sha256"]
    points = [row["position_enu_m"] for row in scene["planned_path"]]
    features = path_features(points, spec["gates"])
    nav = m["observed_navigation"]
    assert nav["local_plans"] >= spec["gates"]["minimum_local_plans"]
    if spec["id"] == "slalom":
        assert features["positive_then_negative_y"]
        assert (
            features["heading_changes_over_30_deg"]
            >= (spec["gates"]["minimum_heading_changes_over_30_deg"])
        )
    elif spec["id"] == "dead_end":
        assert features["entered_then_retreated"]
    else:
        assert result["expected_failure"]
        failure = nav["mission"]["fault"]
        assert failure["reason"] == spec["expected_reason"]
        assert failure["time_s"] <= spec["gates"]["maximum_rejection_time_s"]
        assert verification["response"] == spec["gates"]["expected_policy"]
        assert nav["local_plans"] == 0
        with (path.parent / "events.jsonl").open() as stream:
            scans = [json.loads(line) for line in stream if '"local_plan_wait"' in line]
        assert scans[-1]["failed_scans"] == spec["gates"]["minimum_failed_scans"]
        assert "COMPLETED" not in verification["states"]
    return {"audit": verification, "reference_features": features}


def main():
    catalog = catalogue()
    output = ROOT / "results/autonomy/forest_level3" / ("acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True)
    report = {
        "status": "RUNNING",
        "scope": "LEVEL3_DEVELOPMENT_NOT_PHASE7",
        "catalog": catalog,
        "catalog_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "flights": [],
    }
    baseline = numerical(report["source"]["source_sha256"])
    print(json.dumps({"evidence": str(output)}), flush=True)

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")

    def worker(case_id, estimated):
        folder = output / (case_id + ("-estimated" if estimated else "-truth"))
        folder.mkdir()
        command = [
            sys.executable,
            "-m",
            "navigation.forest_challenge",
            "--scenario",
            case_id,
            "--output-root",
            str(folder),
        ]
        if estimated:
            command.append("--estimated")
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = subprocess.SW_HIDE
        with (folder / "process.log").open("w") as log:
            child = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, startupinfo=startup
            )
            try:
                code = child.wait(timeout=3600)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
        paths = list(folder.glob("forest3-case-*/result.json"))
        assert len(paths) == 1, (code, folder)
        result = json.loads(paths[0].read_text())
        result["child_exit_code"] = code
        return result

    save()
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [
                pool.submit(worker, case["id"], arm)
                for case in catalog["cases"]
                for arm in (False, True)
            ]
            for future in as_completed(futures):
                result = future.result()
                m = json.loads(Path(result["manifest"]).read_text())
                assert numerical(m["source"]["source_sha256"]) == baseline
                assert result["catalog_sha256"] == report["catalog_sha256"]
                result.update(check_flight(result))
                report["flights"].append(result)
                save()
                print(
                    json.dumps(
                        {
                            "case": result["case_id"],
                            "source": result["feedback_source"],
                            "mission_status": result["status"],
                            "audit": "PASS",
                        }
                    ),
                    flush=True,
                )
        expected = {
            (c["id"], s) for c in catalog["cases"] for s in ("IDEAL_BENCHMARK", "ESTIMATED")
        }
        assert {(r["case_id"], r["feedback_source"]) for r in report["flights"]} == expected
        assert hashlib.sha256(SPEC.read_bytes()).hexdigest() == report["catalog_sha256"]
        assert all(
            hashlib.sha256((ROOT / k).read_bytes()).hexdigest() == v for k, v in baseline.items()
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
