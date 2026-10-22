"""Frozen Phase 5 runs in fresh processes, with immutable numerical source checks."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
import uuid
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.unknown import PROTOCOL, ROOT, configuration
from tools.audit_observed_run import audit
from visualization.journal import source_snapshot


def numerical(files):
    return {
        name: sha
        for name, sha in files.items()
        if name.endswith(".py")
        and name.startswith(
            ("core/", "controllers/", "simulation/", "estimation/", "navigation/", "visualization/")
        )
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reuse-result", type=Path)
    args = parser.parse_args()
    protocol = configuration()
    output = ROOT / "results/autonomy/phase5" / ("acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    report = {
        "status": "RUNNING",
        "protocol": protocol,
        "protocol_sha256": hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "flights": [],
        "rejections": [],
    }
    baseline = numerical(report["source"]["source_sha256"])
    print(json.dumps({"evidence": str(output)}), flush=True)

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")

    def record(result):
        m = json.loads(Path(result["manifest"]).read_text())
        assert m["observed_map_protocol"] == protocol
        assert numerical(m["source"]["source_sha256"]) == baseline, (
            "Numerical source changed during execution"
        )
        result["map_audit"] = audit(Path(result["manifest"]))
        if result.get("expected_rejection"):
            case = next(case for case in protocol["rejections"] if case["id"] == result["case_id"])
            rejection = result["map_audit"]["rejection"]
            assert rejection and rejection["time_s"] <= case["maximum_rejection_time_s"]
            report["rejections"].append(result)
        else:
            assert result["status"] == "COMPLETED", result
            report["flights"].append(result)
        save()
        print(
            json.dumps(
                {
                    "case": result["case_id"],
                    "source": result["feedback_source"],
                    "status": result["status"],
                    "expected_rejection": result.get("expected_rejection", False),
                }
            ),
            flush=True,
        )

    save()
    try:
        if args.reuse_result:
            reused = json.loads(args.reuse_result.read_text())
            record(reused)
            report["reused_completed_result"] = str(args.reuse_result)
        for estimated, golden in (
            (False, "fe7fcc1ed47104351288b7b147fd21634d793701eeb4f414ef04d8e979bdee06"),
            (True, "31c0109764b26f99ccf81f424bf2417e215fb06e7d5eb2d4c48a361985d833c4"),
        ):
            result = run_scenario(
                "hover_offset",
                estimated=estimated,
                duration_override=2.0,
                output_root=output / "regression",
            )
            assert result["state_sha256"] == golden
            report["estimated_regression" if estimated else "truth_regression"] = result
        completed = {(r["case_id"], r["feedback_source"]) for r in report["flights"]}
        jobs = [
            (case["id"], estimated)
            for estimated in (False, True)
            for case in protocol["reachable"] + protocol["rejections"]
            if (case["id"], "ESTIMATED" if estimated else "IDEAL_BENCHMARK") not in completed
        ]
        jobs.append(
            ("depth_stale", True)
        )  # deterministic prefix repeat, also an expected rejection

        def worker(number, case, estimated):
            folder = output / f"job-{number:02d}-{case}"
            folder.mkdir()
            command = [
                sys.executable,
                "-m",
                "navigation.unknown",
                "--scenario",
                case,
                "--output-root",
                str(folder),
            ]
            if estimated:
                command.append("--estimated")
            startup = subprocess.STARTUPINFO()
            startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
            startup.wShowWindow = subprocess.SW_HIDE
            with (folder / "process.log").open("w") as log:
                process = subprocess.Popen(
                    command, stdout=log, stderr=subprocess.STDOUT, startupinfo=startup
                )
                code = process.wait(timeout=1200)
            paths = list(folder.glob("observed-case-*/result.json"))
            if len(paths) != 1:
                raise RuntimeError(f"Child result missing; exit {code}: {folder}")
            result = json.loads(paths[0].read_text())
            result["child_exit_code"] = code
            return result

        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [
                pool.submit(worker, n, case, estimated) for n, (case, estimated) in enumerate(jobs)
            ]
            for future in as_completed(futures):
                record(future.result())
        expected = {
            (case["id"], arm) for case in protocol["reachable"] for arm in protocol["feedback_arms"]
        }
        assert {(r["case_id"], r["feedback_source"]) for r in report["flights"]} == expected
        repeats = [
            json.loads(Path(r["manifest"]).read_text())
            for r in report["rejections"]
            if r["case_id"] == "depth_stale" and r["feedback_source"] == "ESTIMATED"
        ]
        assert len(repeats) == 2 and repeats[0]["state_sha256"] == repeats[1]["state_sha256"]
        report["repeat"] = {"state_sha256": repeats[0]["state_sha256"], "bit_identical": True}
        for name, digest in baseline.items():
            assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, (
                "Source file changed mid-suite"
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
