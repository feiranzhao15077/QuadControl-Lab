"""Frozen forest development gates: fresh physical flights and independent audits."""

import argparse
import hashlib
import json
import subprocess
import sys
import uuid
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from navigation.forest import ROOT, configuration, specification_path
from tools.accept_observed_map import numerical
from tools.audit_mission import audit
from visualization.journal import source_snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--level", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()
    spec_file = specification_path(args.level)
    spec, protocol, _case = configuration(args.level)
    output = ROOT / f"results/autonomy/forest_level{args.level}" / (
        "acceptance-" + uuid.uuid4().hex
    )
    output.mkdir(parents=True)
    report = {
        "status": "RUNNING",
        "scope": f"LEVEL{args.level}_DEVELOPMENT_NOT_PHASE7",
        "spec": spec,
        "spec_sha256": hashlib.sha256(spec_file.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "flights": [],
    }
    baseline = numerical(report["source"]["source_sha256"])
    print(json.dumps({"evidence": str(output)}), flush=True)

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")

    def worker(estimated):
        folder = output / ("estimated" if estimated else "truth")
        folder.mkdir()
        command = [
            sys.executable, "-m", "navigation.forest", "--level", str(args.level),
            "--output-root", str(folder),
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
                code = child.wait(timeout=2400)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
                raise
        paths = list(folder.glob("forest-case-*/result.json"))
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
                mpath = Path(result["manifest"])
                manifest = json.loads(mpath.read_text())
                assert manifest["mission_protocol"] == protocol
                assert numerical(manifest["source"]["source_sha256"]) == baseline
                assert result["forest_spec_sha256"] == report["spec_sha256"]
                assert result["status"] == "COMPLETED", result
                result["audit"] = audit(mpath)
                scene = json.loads((mpath.parent / "world.json").read_text())
                assert scene["obstacles"] == spec["obstacles"]
                assert scene["forest"]["level"] == args.level
                assert scene["forest"]["tree_count"] == spec["gates"]["tree_count"]
                assert scene["forest"]["geometry_sha256"] == spec["geometry_sha256"]
                assert (
                    manifest["observed_navigation"]["local_plans"]
                    >= spec["gates"]["minimum_local_plans"]
                )
                assert (
                    manifest["observed_navigation"]["map_revisions"]
                    >= spec["gates"]["minimum_map_revisions"]
                )
                report["flights"].append(result)
                save()
                print(
                    json.dumps(
                        {
                            "source": result["feedback_source"],
                            "status": "COMPLETED",
                            "audit": "PASS",
                        }
                    ),
                    flush=True,
                )
        assert {r["feedback_source"] for r in report["flights"]} == {"IDEAL_BENCHMARK", "ESTIMATED"}
        assert hashlib.sha256(spec_file.read_bytes()).hexdigest() == report["spec_sha256"]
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
