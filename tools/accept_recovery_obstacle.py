"""Freeze one corrected descent-negative fixture, preserving the failed first attempt."""

import argparse
import ast
import hashlib
import json
import uuid
import zipfile
from pathlib import Path

from navigation.recovery_revision import OBSTACLE_SPEC, ROOT, configuration
from tools.accept_recovery_revision import frozen_files, hashes, run_one


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--baseline-root", type=Path, required=True)
    parser.add_argument("--original-campaign", type=Path, required=True)
    args = parser.parse_args()
    original = json.loads(args.original_campaign.read_text())
    assert original["status"] == "FAILED" and original["source_unchanged"]
    prior = next(r for r in original["results"] if r["case_id"] == "blocked_descent")
    prior_flight = json.loads(Path(prior["flight_manifest"]).read_text())
    assert "TAKEOFF_BOOTSTRAP_UNCERTIFIED" in prior_flight["reason"]
    source = ROOT / "navigation/recovery_revision.py"
    with zipfile.ZipFile(original["source_archive"]) as archive:
        old_tree = ast.parse(archive.read("navigation/recovery_revision.py").decode())
    new_tree = ast.parse(source.read_text(encoding="utf-8"))
    physical = {
        "EuclideanObservedMap",
        "certified_stop",
        "RevisedLandingCoordinator",
        "RevisedLandingMission",
    }

    def nodes(tree):
        return {
            n.name: ast.dump(n, include_attributes=False)
            for n in tree.body
            if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in physical
        }

    old, new = nodes(old_tree), nodes(new_tree)
    assert set(old) == physical and old == new
    for name, digest in original["source_sha256"].items():
        if (
            name.startswith(("controllers/", "core/", "estimation/", "simulation/", "navigation/"))
            and name != "navigation/recovery_revision.py"
        ):
            assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, name
    spec = json.loads(OBSTACLE_SPEC.read_text())
    task = spec["tasks"][0]
    configuration(task["id"])
    folder = args.output_root / ("obstacle-supplement-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    files = sorted(
        {
            *frozen_files(),
            ROOT / "tools/accept_recovery_obstacle.py",
            ROOT / "docs/navigation/recovery_obstacle_protocol.md",
        }
    )
    before = hashes(files)
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for file in files:
            archive.write(file, file.relative_to(ROOT).as_posix())
    manifest = {
        "status": "RUNNING",
        "source_sha256": before,
        "source_archive": str(folder / "source.zip"),
        "original_campaign_sha256": hashlib.sha256(args.original_campaign.read_bytes()).hexdigest(),
        "original_failed_case_retained": prior,
        "task": task,
        "physical_algorithm_ast_unchanged": True,
        "physical_algorithm_ast_sha256": {
            k: hashlib.sha256(v.encode()).hexdigest() for k, v in new.items()
        },
    }
    path = folder / "manifest.json"
    path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(json.dumps({"supplement": str(path), "status": "RUNNING"}), flush=True)
    result = run_one(task, folder, args.baseline_root)
    manifest.update(result=result, source_unchanged=hashes(files) == before)
    manifest["status"] = (
        "PASS" if result["audit_status"] == "PASS" and manifest["source_unchanged"] else "FAILED"
    )
    path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(
        json.dumps({"supplement": str(path), "status": manifest["status"], "result": result}),
        flush=True,
    )
    if manifest["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
