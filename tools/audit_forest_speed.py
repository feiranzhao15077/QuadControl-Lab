"""Independent original-gate evidence replay for one frozen L2 speed task."""

import argparse
import hashlib
import json
from pathlib import Path

from navigation.guarded_forest_development import configuration
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_noise import audit as noise_audit
from tools.audit_takeoff import audit as startup_audit


def audit(path, case_id):
    path = Path(path)
    m = json.loads(path.read_text())
    spec, _, protocol, _ = configuration(case_id)
    assert m["known_map_protocol"] == protocol
    speed = protocol["forest_speed_experiment"]["reference_speed_mps"]
    assert m["metrics"]["reference_speed_mps"] <= speed + 1e-12
    # Ensure this actually exercised the intended tier rather than only holds.
    if m["status"] == "COMPLETED":
        assert m["metrics"]["reference_speed_mps"] >= speed - 0.005
    result = dict(
        noise_audit=noise_audit(path, case_id, guarded=True, forest=True),
        startup_audit=startup_audit(path),
        bootstrap_audit=bootstrap_audit(path),
        speed_audit=dict(reference_speed_mps=speed,
                         exercised_reference_speed_mps=m["metrics"]["reference_speed_mps"],
                         baseline_reference_speed_mps=spec["baseline_reference_speed_mps"],
                         unchanged_physical_and_estimator_gates=True,
                         source_manifest_sha256=hashlib.sha256(path.read_bytes()).hexdigest()),
    )
    with path.with_name("speed-evidence-audit.json").open("x") as output:
        json.dump(result, output, indent=2)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--case", required=True)
    args = parser.parse_args()
    audit(args.manifest, args.case)


if __name__ == "__main__":
    main()
