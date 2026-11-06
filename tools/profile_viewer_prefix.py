"""Profile a declared live-viewer prefix without launching another Editor flight."""

import argparse
import cProfile
import os
from pathlib import Path
import pstats
import time
import uuid
from itertools import islice

from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from visualization.__main__ import ViewerSession
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[1]
START, END = 30., 32.


class ProfiledSession(ViewerSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.profiler = cProfile.Profile()
        self.profile_started = None
        self.cpu_started = None
        self.thread_started = None
        self.profile_wall = self.profile_cpu = self.profile_thread = None

    def accept(self, sample):
        if sample.sim_time_s >= END:
            self.profiler.disable()
            self.profile_wall = time.perf_counter() - self.profile_started
            self.profile_cpu = time.process_time() - self.cpu_started
            self.profile_thread = time.thread_time() - self.thread_started
            raise KeyboardInterrupt("declared viewer diagnostic prefix ended")
        if sample.sim_time_s >= START and self.profile_started is None:
            self.profile_started = time.perf_counter()
            self.cpu_started = time.process_time()
            self.thread_started = time.thread_time()
            self.profiler.enable()
        return super().accept(sample)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--prepared-state-imu", action="store_true")
    parser.add_argument("--reuse-depth-crosses", action="store_true")
    parser.add_argument("--prepared-inertia", action="store_true")
    args = parser.parse_args()
    args.reuse_depth_crosses = args.reuse_depth_crosses or args.prepared_inertia
    args.prepared_state_imu = args.prepared_state_imu or args.reuse_depth_crosses
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(name) == "1"
    output = args.output_root / ("viewer-prefix-profile-" + uuid.uuid4().hex)
    output.mkdir(parents=True)
    write(output / "protocol.json", dict(scope="Headless live-viewer diagnostic prefix with profiler overhead.",
                                          interval_s=[START, END], interruption_s=END,
                                          prepared_state_imu=args.prepared_state_imu,
                                          reuse_depth_crosses=args.reuse_depth_crosses,
                                          prepared_inertia=args.prepared_inertia))
    print(output, flush=True)
    server = DisplayServer(port=0)
    server.start()
    session = ProfiledSession(argparse.Namespace(
        source=None, live_mission="forest_l1_medium", curve_speed_100=True, autoplay=True,
        prepared_state_imu=args.prepared_state_imu,
        reuse_depth_crosses=args.reuse_depth_crosses,
        prepared_inertia=args.prepared_inertia,
        output_root=output / "runs", duration=10, attitude_step=False, once=True,
    ), server)
    try:
        session.run()
    except KeyboardInterrupt as error:
        assert str(error) == "declared viewer diagnostic prefix ended"
    finally:
        session.profiler.disable()
        session.profiler.dump_stats(str(output / "profile.pstats"))
        session.stop.set()
        server.close()
    manifest, = output.glob("runs/*/flight/*/manifest.json")
    assert read(manifest)["status"] == "INTERRUPTED" and read(manifest)["sample_count"] == 32000
    reference = read(ROOT / "results/autonomy/curve_speed_100_sparse_original_start_summary.json")["manifest"]
    baseline = Path(reference["path"])
    assert sha(baseline) == reference["sha256"]
    with manifest.with_name("samples.csv").open("rb") as actual, baseline.with_name("samples.csv").open("rb") as expected:
        count = 0
        for a, b in zip(islice(actual, 32001), islice(expected, 32001), strict=True):
            assert a == b
            count += 1
    assert count == 32001
    numeric_prefix = {}
    for name in ("samples.csv", "controls.jsonl", "depth.jsonl", "front-depth.jsonl",
                 "estimation.jsonl", "measurement-noise.jsonl", "clearance.csv"):
        with manifest.with_name(name).open("rb") as actual, baseline.with_name(name).open("rb") as expected:
            size = 0
            while block := actual.read(262144):
                assert expected.read(len(block)) == block, name
                size += len(block)
        numeric_prefix[name] = dict(bytes=size, identical=True)
    stats = pstats.Stats(session.profiler)
    functions = [dict(file=key[0], line=key[1], function=key[2], calls=value[1],
                      self_s=value[2], cumulative_s=value[3]) for key, value in stats.stats.items()]
    write(output / "result.json", dict(
        scope="Profile diagnostic, no Editor load, includes profiler overhead.",
        physical_manifest=str(manifest), identical_prefix_samples=32000,
        interval_s=[START, END], prepared_state_imu=args.prepared_state_imu,
        reuse_depth_crosses=args.reuse_depth_crosses,
        prepared_inertia=args.prepared_inertia,
        numeric_prefix=numeric_prefix, wall_s=session.profile_wall, process_cpu_s=session.profile_cpu,
        thread_cpu_s=session.profile_thread, functions=sorted(functions, key=lambda x:x["cumulative_s"], reverse=True)))
    print(dict(wall_s=session.profile_wall, thread_cpu_s=session.profile_thread), flush=True)
    for row in sorted(functions, key=lambda x:x["cumulative_s"], reverse=True)[:18]:
        print(row, flush=True)


if __name__ == "__main__":
    main()
