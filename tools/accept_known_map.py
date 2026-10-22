"""Run frozen Phase 4 development cases, retaining every planning and physical run."""

from __future__ import annotations

import hashlib
import json
import uuid

from navigation.benchmark import run_scenario
from navigation.known_map import PROTOCOL, ROOT, configuration, prepare, run_case
from visualization.journal import source_snapshot


def main():
    protocol = configuration()
    output = ROOT / "results/autonomy/phase4" / ("acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    print(json.dumps({"evidence": str(output)}), flush=True)
    report = {
        "status": "RUNNING",
        "protocol": protocol,
        "protocol_sha256": hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
        "planning_repeats": [],
        "rejections": [],
        "flights": [],
    }

    def save():
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")

    save()
    try:
        for case in protocol["reachable"]:
            first, second = prepare(case, protocol), prepare(case, protocol)
            assert first.planning["points_enu_m"] == second.planning["points_enu_m"]
            report["planning_repeats"].append(
                {"case_id": case["id"], "identical": True, "world_sha256": first.world_sha256}
            )
        for case in protocol["rejections"]:
            result = run_case(case["id"], output_root=output / "rejections")
            report["rejections"].append(result)
            save()
            assert result["expected_rejection"] and not result["plant_started"], result
        # The shared runner changed composition; verify the old two-second numerical path once.
        regression = run_scenario(
            "hover_offset", duration_override=2.0, output_root=output / "truth-regression"
        )
        assert (
            regression["state_sha256"]
            == "fe7fcc1ed47104351288b7b147fd21634d793701eeb4f414ef04d8e979bdee06"
        )
        report["phase2_regression"] = regression
        save()
        for estimated in (False, True):
            for name in ["braking_reserve", *(case["id"] for case in protocol["reachable"])]:
                result = run_case(name, estimated=estimated, output_root=output / "missions")
                report["flights"].append(result)
                save()
                print(
                    json.dumps(
                        {
                            "case": name,
                            "estimated": estimated,
                            "status": result["status"],
                            "continuous_audit": result.get("continuous_audit"),
                        }
                    ),
                    flush=True,
                )
                assert result["status"] == "COMPLETED", result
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
