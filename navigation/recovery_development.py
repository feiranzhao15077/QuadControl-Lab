"""Frozen opt-in backup-position stopping trials in the existing L2 forest."""

import argparse
import hashlib
import json
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import ROOT, run_scenario
from navigation.forest import ForestMission
from navigation.forest import configuration as forest_configuration
from navigation.guarded_forest_development import configuration as delayed_configuration

SPEC = ROOT / "configs/autonomy/position_recovery_v1.json"


class RecoveryForestMission(ForestMission):
    """Turn a sensor-side failover into the existing certified fault-stop response."""

    def __init__(self, *args):
        super().__init__(*args)
        self.pending_recovery = None

    def navigation_recovery_event(self, event):
        if self.pending_recovery is not None or self.coordinator.failure is not None:
            raise RuntimeError("Repeated or late recovery event")
        self.pending_recovery = dict(event)

    def control(self, step, state, source):
        if self.pending_recovery is not None:
            event, self.pending_recovery = self.pending_recovery, None
            self.coordinator.begin_stop(step, state, "PRIMARY_POSITION_TIMEOUT_BACKUP_STOP")
            self.coordinator.failure["position_failover"] = event
        super().control(step, state, source)


def configuration(case_id):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    for name, digest in spec["dependencies"].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Recovery dependency changed: {name}")
    task = next((row for row in spec["tasks"] if row["id"] == case_id), None)
    if task is None:
        raise ValueError("Unknown frozen recovery case")
    _, _, protocol, case = delayed_configuration(task["base_delayed_case"])
    protocol["protocol_id"] = spec["protocol_id"]
    protocol["position_transport"] = dict(spec["primary_transport"])
    protocol["position_recovery"] = {
        **spec["recovery"],
        "backup_seed": task["backup_seed"],
        "backup_dropout_start_s": task["backup_dropout_start_s"],
    }
    protocol["recovery_task"] = dict(task)
    protocol["recovery_protocol_sha256"] = hashlib.sha256(SPEC.read_bytes()).hexdigest()
    return spec, task, protocol, case


def run_case(case_id, output_root):
    spec, task, protocol, case = configuration(case_id)
    forest, _, _ = forest_configuration(2)
    base = json.loads((ROOT / "configs/autonomy/phase2_truth_navigation.json").read_text())
    mission = RecoveryForestMission(forest, protocol, case, True, base)
    folder = Path(output_root) / ("recovery-case-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    result_path = folder / "result.json"
    result_path.write_text(json.dumps({"case_id": case_id, "status": "RUNNING"}, indent=2))
    try:
        run_scenario(
            case_id,
            estimated=True,
            mission=mission,
            output_root=folder / "flight",
            measurement_noise=protocol["measurement_noise"],
        )
    except Exception as error:
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        error_text = repr(error)
    else:
        error_text = None
    paths = list((folder / "flight").glob("*-nav-*/manifest.json"))
    if len(paths) != 1:
        raise RuntimeError("Expected exactly one flight manifest")
    manifest = json.loads(paths[0].read_text(encoding="utf-8"))
    result = {
        "case_id": case_id,
        "expectation": task["expectation"],
        "status": manifest["status"],
        "reason": manifest["reason"],
        "exception": error_text,
        "manifest": str(paths[0]),
        "spec_sha256": hashlib.sha256(SPEC.read_bytes()).hexdigest(),
        "scope": spec["scope"],
    }
    result_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({"result": str(result_path), **result}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run_case(args.case, args.output_root)


if __name__ == "__main__":
    main()
