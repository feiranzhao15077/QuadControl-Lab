"""Sequential disabled/rejected/late flights, preserving every original outcome."""

import argparse
import json
import os
import pickle
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.accept_through_live import make_mission as make_live
from tools.audit_through_fallback import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_fallback_v1.json"


def make_mission(spec, task):
    if task["role"] not in {"disabled", "reject", "late"}:
        raise ValueError("Unknown frozen fallback role")
    mission = make_live(spec["mission"], task["role"])
    # The original constructor maps non-injection roles to nominal. Explicitly
    # disable optional proposals for this protocol's fresh reference baseline.
    mission.navigator.async_role = task["role"]
    mission.protocol["through_fallback"] = task
    return mission


def worker_reply(mission, folder, role):
    future = mission.navigator.broker.future
    if role == "disabled":
        assert future is None
    else:
        assert future is not None and future.done(), "Worker has not completed after full flight"
        reply = future.result(timeout=0)
        (folder / "worker-reply.pkl").write_bytes(pickle.dumps(reply, protocol=5))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(name) == "1"
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    output = args.output_root / ("through-fallback-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results, baseline = [], None
    for task in spec["tasks"]:
        folder = output / task["id"]
        folder.mkdir()
        write(folder / "task.json", task)
        mission = None
        try:
            mission = make_mission(spec, task)
            try:
                run_scenario(mission.case["id"], estimated=True, mission=mission,
                             output_root=folder / "flight",
                             measurement_noise=mission.protocol["measurement_noise"])
            except BaseException:
                (folder / "flight-exception.txt").write_text(
                    traceback.format_exc(), encoding="utf-8")
            finally:
                mission.navigator.close()
            worker_reply(mission, folder, task["role"])
            (path,) = (folder / "flight").glob("*/manifest.json")
            result = audit(path, spec, task, folder, baseline)
            if baseline is None:
                baseline = path
        except BaseException:
            if mission is not None:
                mission.navigator.close()
            (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            paths = list((folder / "flight").glob("*/manifest.json"))
            result = {"status": "FAIL", "manifest": str(paths[0]) if len(paths) == 1 else None}
        write(folder / "result.json", result)
        results.append({"id": task["id"], **result})
        print(json.dumps({k: v for k, v in results[-1].items() if k not in {
            "physical_audits", "candidate_main_tail_independent_audit"}}), flush=True)
        if result["status"] != "PASS":
            break
    source_check(output)
    verdict = {"status": "PASS" if len(results) == len(spec["tasks"])
               and all(r["status"] == "PASS" for r in results) else "FAIL",
               "results": results, "unrun": [t["id"] for t in spec["tasks"][len(results):]]}
    write(output / "result.json", verdict)
    if verdict["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
