"""Reference-only design screen on a saved estimated-observation request; not flight."""

import argparse
import json
import pickle
import time
import uuid
from pathlib import Path

import numpy as np

from navigation import through_live_worker as worker
from navigation.async_curve_worker import restore_map
from navigation.curve_certificate import CurveSegment
from navigation.curve_runway_limited import split_runway_proof
from tools.accept_continuous_curve import minimum_reference_speed
from tools.accept_curve_coverage import write
from tools.accept_rolling import sha
from visualization.journal import source_snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--request", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    output = args.output_root / ("through-chain-design-" + uuid.uuid4().hex)
    output.mkdir()
    original = pickle.loads(args.request.read_bytes())
    spec = {"scope": "OFFLINE_KNOWN_OBSERVATION_REFERENCE_ONLY_NOT_REALTIME_OR_FLIGHT",
            "request": str(args.request), "request_sha256": sha(args.request),
            "terminal_speeds_mps": [8/13, 12/13], "following_target_enu_m": [6., 1., 2.5],
            "following_fraction": .55, "lead_s": .2, "diagnostic_timeout_s": 2.}
    write(output / "protocol.json", spec)
    write(output / "source.json", source_snapshot(Path(__file__).resolve().parents[1],
                                                  output / "source.zip"))

    class Serial:
        def proof(self, data, *arguments, **kwargs):
            return split_runway_proof(restore_map(data), *arguments)

    worker._SPANS = Serial()
    results = []
    for index, speed in enumerate(spec["terminal_speeds_mps"]):
        request = {**original, "terminal_velocity_mps": [speed, 0., 0.],
                   "test_delay_s": 0., "deadline_wall": time.perf_counter() + 2.}
        result = worker.solve(request)
        write(output / (str(index) + ".result.json"), result)
        summary = {"terminal_speed_mps": speed, "accepted": result["accepted"],
                   "reason": result["reason"]}
        if result["accepted"]:
            curve = CurveSegment(result["proof"]["start_s"], result["proof"]["duration_s"],
                                  result["proof"]["controls_enu_m"])
            join = curve.start_s + np.ceil(curve.duration_s * .55 / .01) * .01 + .2
            summary.update(duration_s=curve.duration_s,
                           minimum_reference_speed_before_next_join_mps=
                               minimum_reference_speed(result["proof"], join),
                           next_join_s=join,
                           next_join_position_m=curve.derivative(join, 0).tolist(),
                           next_target_distance_m=float(np.linalg.norm(
                               np.array(spec["following_target_enu_m"])
                               - curve.derivative(join, 0))))
        results.append(summary)
    write(output / "result.json", {"status": "DESIGN_SCREEN_ONLY", "results": results})
    print(output)
    print(json.dumps(results))


if __name__ == "__main__":
    main()
