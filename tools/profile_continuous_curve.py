"""Profile an explicit two-second prefix window on the frozen M3 nominal mission."""

import argparse
import cProfile
import json
import pstats
import time
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.continuous_curve import SPEC, ContinuousCurveMission
from tools.accept_rolling import read, sha

START_S, END_S = 50., 52.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--braking-sight", action="store_true",
                       help="Profile the validated M4 forward-depth mission")
    modes.add_argument("--screened-planner", action="store_true",
                       help="Profile the exact M4 screened-planner flight prefix")
    args = parser.parse_args()
    output = args.output_root.resolve() / ("profile-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    print(json.dumps({"profile_output": str(output)}), flush=True)
    profile = cProfile.Profile()
    enabled = False
    if args.braking_sight or args.screened_planner:
        from navigation.braking_sight import BrakingSightMission
        from navigation.runtime_curve import ScreenedPlanningSightMission
        from tools.accept_braking_sight import SPEC as SIGHT_SPEC
        from tools.accept_curve_forward import SPEC as FRONT_SPEC

        mission_class = ScreenedPlanningSightMission if args.screened_planner else BrakingSightMission
        mission = mission_class(read(SPEC), {**read(FRONT_SPEC), **read(SIGHT_SPEC)}, "sight_nominal")
    else:
        mission = ContinuousCurveMission(read(SPEC), "nominal")
    started = time.perf_counter()

    def observe(sample):
        nonlocal enabled
        if sample.sim_time_s >= END_S:
            profile.disable()
            raise KeyboardInterrupt("declared M4 profiling prefix ended")
        if not enabled and sample.sim_time_s >= START_S:
            profile.enable()
            enabled = True

    try:
        run_scenario(mission.case["id"], estimated=True, mission=mission,
                     output_root=output / "flight", on_sample=observe,
                     measurement_noise=mission.protocol["measurement_noise"])
    except KeyboardInterrupt as exc:
        if str(exc) != "declared M4 profiling prefix ended":
            raise
    finally:
        profile.disable()
        profile.dump_stats(str(output / "profile.pstats"))
    path = next((output / "flight").glob("*/manifest.json"))
    manifest = read(path)
    assert manifest["status"] == "INTERRUPTED" and manifest["sample_count"] == 52000 and enabled
    stats = pstats.Stats(profile)
    functions = [{"file": k[0], "line": k[1], "function": k[2], "calls": data[1],
                  "self_s": data[2], "cumulative_s": data[3]} for k, data in stats.stats.items()]
    summary = {"scope": "C_PROFILE_DIAGNOSTIC_PREFIX_WITH_INSTRUMENTATION_OVERHEAD",
               "braking_sight": args.braking_sight,
               "profile_sim_interval_s": [START_S, END_S],
               "profile_total_s": stats.total_tt, "prefix_wall_s": time.perf_counter() - started,
               "physical_manifest": str(path), "physical_state_sha256": manifest["state_sha256"],
               "source_zip_sha256": sha(path.with_name("source.zip")),
               "functions": sorted(functions, key=lambda row: row["cumulative_s"], reverse=True)}
    if args.screened_planner:
        summary["screened_planner"] = True
    (output / "profile-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"profile_output": str(output), "profile_total_s": stats.total_tt}), flush=True)


if __name__ == "__main__":
    main()
