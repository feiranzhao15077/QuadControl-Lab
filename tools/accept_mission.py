"""Fresh-process Phase 6 development gate; never overwrite previous runs."""

import argparse
import hashlib
import json
import subprocess
import sys
import uuid
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.full_mission import PROTOCOL, ROOT, configuration
from tools.accept_observed_map import numerical
from tools.audit_mission import audit
from visualization.journal import source_snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reuse-suite", type=Path)
    args = parser.parse_args()
    p = configuration()
    output = ROOT / "results/autonomy/phase6" / ("acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True)
    report = {
        "status": "RUNNING",
        "protocol": p,
        "protocol_sha256": hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "flights": [],
        "faults": [],
    }
    baseline = numerical(report["source"]["source_sha256"])
    print(json.dumps({"evidence": str(output)}), flush=True)

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")

    def record(result, reused=False):
        mpath = Path(result["manifest"])
        m = json.loads(mpath.read_text())
        if reused:
            # no_path_world is accessed only by the no_path branch. All remaining
            # protocol inputs and the entire numerical source closure must match.
            assert result["case_id"] != "no_path"
            excluded = {"protocol_id", "revision_reason", "no_path_world"}
            def project(row):
                return {k: v for k, v in row.items() if k not in excluded}
            assert project(m["mission_protocol"]) == project(p)
            result["reuse"] = {
                "original_suite": str(args.reuse_suite.resolve()),
                "original_protocol_id": m["mission_protocol"]["protocol_id"],
                "case_relevant_inputs_identical": True,
                "excluded_nonconsumed_keys": sorted(excluded),
            }
        else:
            assert m["mission_protocol"] == p
        assert numerical(m["source"]["source_sha256"]) == baseline
        result["audit"] = audit(mpath)
        if result["case_id"] == p["reachable"][0]["id"]:
            assert result["status"] == "COMPLETED", result
            report["flights"].append(result)
        else:
            assert result["expected_failure"], result
            report["faults"].append(result)
        save()
        print(
            json.dumps(
                {
                    "case": result["case_id"],
                    "source": result["feedback_source"],
                    "status": result["status"],
                    "audit": "PASS",
                    "reused": reused,
                }
            ),
            flush=True,
        )

    save()
    try:
        old = json.loads(args.reuse_suite.read_text()) if args.reuse_suite else None
        for estimated, golden in (
            (False, "fe7fcc1ed47104351288b7b147fd21634d793701eeb4f414ef04d8e979bdee06"),
            (True, "31c0109764b26f99ccf81f424bf2417e215fb06e7d5eb2d4c48a361985d833c4"),
        ):
            if old:
                result = old["estimated_regression" if estimated else "truth_regression"]
                prior = json.loads(Path(result["manifest"]).read_text())
                assert numerical(prior["source"]["source_sha256"]) == baseline
            else:
                result = run_scenario(
                    "hover_offset",
                    estimated=estimated,
                    duration_override=2.0,
                    output_root=output / "regression",
                )
            assert result["state_sha256"] == golden
            report["estimated_regression" if estimated else "truth_regression"] = result
        jobs = [(p["reachable"][0]["id"], arm) for arm in (False, True)]
        jobs += [
            (fault["id"], arm)
            for fault in p["fault_cases"]
            for arm in (False, True)
            if arm or not fault.get("estimated_only")
        ]
        jobs.append(("localization_stale", True))
        if old:
            for path in sorted(args.reuse_suite.parent.glob("job-*/mission-case-*/result.json")):
                result = json.loads(path.read_text())
                if result["case_id"] == "no_path":
                    continue
                record(result, reused=True)
                jobs.remove((result["case_id"], result["feedback_source"] == "ESTIMATED"))
            report["reused_suite_status"] = old["status"]
            report["reused_suite_manifest_sha256"] = hashlib.sha256(
                args.reuse_suite.read_bytes()
            ).hexdigest()

        def worker(number, case, estimated):
            folder = output / f"job-{number:02d}-{case}"
            folder.mkdir()
            command = [
                sys.executable,
                "-m",
                "navigation.full_mission",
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
                try:
                    code = process.wait(timeout=1800)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    raise
            paths = list(folder.glob("mission-case-*/result.json"))
            assert len(paths) == 1, (case, code, str(folder))
            result = json.loads(paths[0].read_text())
            result["child_exit_code"] = code
            return result

        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(worker, n, case, arm) for n, (case, arm) in enumerate(jobs)]
            for future in as_completed(futures):
                record(future.result())
        assert len(report["flights"]) == 2 and len(report["faults"]) == 12
        repeats = [
            json.loads(Path(r["manifest"]).read_text())
            for r in report["faults"]
            if r["case_id"] == "localization_stale"
        ]
        assert len(repeats) == 2 and repeats[0]["state_sha256"] == repeats[1]["state_sha256"]
        report["deterministic_failure_repeat"] = {
            "bit_identical": True,
            "state_sha256": repeats[0]["state_sha256"],
        }
        for name, digest in baseline.items():
            assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, (
                "Numerical source changed mid-suite"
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
