"""Run frozen truth-navigation scenarios against the formal Python plant."""

from __future__ import annotations

import argparse
import json
import uuid

from navigation.benchmark import ROOT, configuration, run_scenario


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", default="hover_offset")
    parser.add_argument("--suite", action="store_true")
    parser.add_argument(
        "--estimated", action="store_true", help="Use the independent aided inertial estimator"
    )
    parser.add_argument(
        "--fault",
        choices=[
            "position_dropout",
            "stale_imu",
            "wrong_source",
            "invalid_fields",
            "position_outlier",
        ],
    )
    args = parser.parse_args()
    if args.suite:
        protocol, _ = configuration("hover_offset")
        protocol_id = (
            json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
                "protocol_id"
            ]
            if args.estimated
            else protocol["protocol_id"]
        )
        results = [
            run_scenario(row["id"], estimated=args.estimated) for row in protocol["scenarios"]
        ]
        path = (
            ROOT
            / ("results/autonomy/phase3" if args.estimated else "results/autonomy/phase2")
            / ("suite-" + uuid.uuid4().hex + ".json")
        )
        with path.open("x") as stream:
            json.dump(
                {
                    "protocol_id": protocol_id,
                    "results": results,
                    "status": "PASS"
                    if all(r["status"] == "COMPLETED" for r in results)
                    else "FAIL",
                },
                stream,
                indent=2,
            )
        print(path)
        if any(row["status"] != "COMPLETED" for row in results):
            raise SystemExit(1)
    else:
        result = run_scenario(
            args.scenario,
            estimated=args.estimated,
            fault=args.fault,
            duration_override=4.0 if args.fault else None,
        )
        if result["status"] != "COMPLETED":
            raise SystemExit(1)


if __name__ == "__main__":
    main()
