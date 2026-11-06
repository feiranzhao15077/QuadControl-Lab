"""Frozen observed-map future-join flight; retain every attempt and failure."""

import argparse
import json
import os
import traceback
import uuid
from pathlib import Path

from navigation.async_curve_mission import AsyncCurveMission
from navigation.benchmark import run_scenario
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_async_curve import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/async_curve_v6.json"


def make_mission(spec, role):
    folder = ROOT / "configs/autonomy"
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    tier["protocol_id"] = spec["protocol_id"]
    return AsyncCurveMission(
        tier,
        tier["tasks"][0],
        read(folder / "phase2_truth_navigation.json"),
        read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
        async_settings=spec["settings"],
        role=role,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--spec", type=Path, default=SPEC)
    parser.add_argument(
        "--role", choices=("nominal", "stale", "late", "reject", "disabled"), default="nominal"
    )
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(key) == "1", key
    spec = read(args.spec)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    out = args.output_root / ("async-curve-" + uuid.uuid4().hex)
    out.mkdir(parents=True)
    (out / "protocol.json").write_bytes(args.spec.read_bytes())
    write(out / "source.json", source_snapshot(ROOT, out / "source.zip"))
    print(out, flush=True)
    try:
        mission = make_mission(spec, args.role)
        try:
            run_scenario(
                mission.case["id"],
                estimated=True,
                mission=mission,
                output_root=out / "flight",
                measurement_noise=mission.protocol["measurement_noise"],
            )
        except BaseException:
            (out / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        (manifest,) = (out / "flight").glob("*/manifest.json")
        sight = read(ROOT / "configs/autonomy/curve_forward_v1.json") | read(
            ROOT / "configs/autonomy/curve_braking_sight_v1.json"
        )
        sight["front"]["camera"]["range_m"] = 6.0
        result = audit(manifest, spec, args.role, sight)
        source_check(out)
        write(out / "result.json", result)
        print(json.dumps(result), flush=True)
    except BaseException:
        write(out / "result.json", {"status": "FAIL", "role": args.role})
        (out / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
