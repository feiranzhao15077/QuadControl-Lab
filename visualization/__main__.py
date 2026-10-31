"""python -m visualization export|serve --help"""

from __future__ import annotations

import argparse
import hashlib
import json
import queue
import threading
import time
import uuid
from pathlib import Path

from visualization.journal import RunJournal
from visualization.protocol import SCHEMA, PoseSample
from visualization.replay import export_replay, load_replay
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[1]


class ResetRun(Exception):
    pass


class ViewerSession:
    """Wall-clock pacing and UI requests live here, outside the fixed-step simulation."""

    def __init__(self, args: argparse.Namespace, server: DisplayServer) -> None:
        self.args, self.server = args, server
        self.source = load_replay(args.source) if args.source is not None else None
        self.stop = threading.Event()
        self.current: PoseSample | None = None
        self.journal: RunJournal | None = None
        self.paused = not args.autoplay
        self.completed = False
        self.run_id = ""
        self.sequence = 0
        self._origin = 0.0
        self._heartbeat = 0.0
        self._next_display = 0.0
        self._seen: dict[str, dict[str, object]] = {}
        self.monitor_replay = None
        self.recompute_enabled = getattr(args, "monitor_recompute", False)
        self.playback_rate = getattr(args, "playback_rate", 1.0)
        if self.recompute_enabled and (
            self.source is None or self.source.path.name != "trajectory.csv"
        ):
            raise ValueError("Monitor recompute requires the original recorded trajectory.csv")
        if not 0.25 <= self.playback_rate <= 4 or (self.source is None and self.playback_rate != 1):
            raise ValueError("Playback rate must be 0.25..4 and applies only to recordings")

    def publish(self) -> None:
        if self.current is None:
            return
        self.sequence += 1
        state = "COMPLETED" if self.completed else "PAUSED" if self.paused else "RUNNING"
        label = str(self.source.path) if self.source else "LIVE / FIXED ATTITUDE BENCHMARK"
        message = self.current.frame(
            run_id=self.run_id,
            sequence=self.sequence,
            source_sha256=self.source.sha256 if self.source else self._configuration_hash,
            source_label=label,
            playback_state=state,
            mode="MONITOR_REPLAY"
            if self.monitor_replay is not None
            else "REPLAY"
            if self.source
            else "LIVE_TRUTH_BENCHMARK",
        )
        if self.monitor_replay is not None:
            message["heading_monitor"] = self.monitor_replay.snapshot(self.current.sim_time_s)
        elif self.source is not None and self.source.monitor is not None:
            message["heading_monitor"] = self.source.monitor.at(self.current.sim_time_s)
        if "heading_monitor" in message:
            message["heading_monitor_valid"] = message["heading_monitor"] is not None
        self.server.publish(message)
        self._heartbeat = time.monotonic()

    def commands(self) -> None:
        for _ in range(32):
            try:
                command = self.server.commands.get_nowait()
            except queue.Empty:
                break
            message = command.message
            raw_request_id = message.get("request_id")
            request_id = raw_request_id if isinstance(raw_request_id, str) else ""
            action = message.get("action")
            valid = (
                message.get("schema") == SCHEMA
                and message.get("kind") == "command"
                and message.get("run_id") == self.run_id
                and 0 < len(request_id) <= 80
                and action in ("play", "pause", "reset", "rebuild_monitor")
            )
            ack: dict[str, object] = {
                "schema": SCHEMA,
                "kind": "ack",
                "run_id": self.run_id,
                "request_id": request_id if isinstance(request_id, str) else "",
                "accepted": valid,
                "reason": "" if valid else "invalid/stale command",
                "state_index": self.current.state_index if self.current else 0,
                "sim_time_s": self.current.sim_time_s if self.current else 0.0,
            }
            if valid and request_id in self._seen:
                self.server.reply(command, self._seen[request_id])
                continue
            if valid and action == "play" and self.completed:
                ack.update(accepted=False, reason="completed run requires reset")
            elif valid and action == "play":
                self.paused = False
                self._origin = (
                    time.monotonic()
                    - (self.current.sim_time_s if self.current else 0) / self.playback_rate
                )
            elif valid and action == "pause":
                self.paused = True
            elif valid and action == "rebuild_monitor":
                if self.monitor_replay is None:
                    ack.update(
                        accepted=False, reason="rebuild requires recorded-sensor recompute mode"
                    )
                elif self.paused or self.completed:
                    ack.update(accepted=False, reason="resume recorded sensors before rebuilding")
                else:
                    admitted, reason = self.monitor_replay.queue_rebuild(
                        message, self.current.sim_time_s
                    )
                    ack.update(
                        accepted=admitted,
                        reason=reason,
                        outcome="QUEUED" if admitted else "REJECTED",
                    )
            self.server.reply(command, ack)
            if valid:
                if len(self._seen) >= 256:
                    self._seen.pop(next(iter(self._seen)))
                self._seen[request_id] = ack
            if self.journal is not None:
                self.journal.event(
                    {
                        "sim_time_s": self.current.sim_time_s if self.current else 0,
                        "action": action,
                        **ack,
                    }
                )
            if valid and action == "reset":
                self.paused = True
                raise ResetRun
            self.publish()

    def wait_boundary(self, target_time: float) -> None:
        while not self.stop.is_set():
            self.commands()
            if self.monitor_replay is not None:
                self.monitor_replay.poll()
            now = time.monotonic()
            if now - self._heartbeat >= 0.1:
                self.publish()
            if not self.paused and now >= self._origin + target_time / self.playback_rate:
                return
            self.stop.wait(0.005)
        raise KeyboardInterrupt

    def accept(self, sample: PoseSample) -> None:
        # This callback observes x_(k+1); pause commands stop before the next step.
        self.current = sample
        assert self.journal is not None
        self.journal.sample(sample)
        if sample.sim_time_s + 1e-12 >= self._next_display:
            self.publish()
            self._next_display = sample.sim_time_s + 0.02
        self.wait_boundary(sample.sim_time_s)

    def run(self) -> None:
        from experiments.autonomy.live_benchmark import run_live_benchmark

        self._configuration_hash = hashlib.sha256(
            (ROOT / "configs/quad_params.yaml").read_bytes()
            + (ROOT / "configs/simulation_params.yaml").read_bytes(),
        ).hexdigest()
        while not self.stop.is_set():
            self.run_id = f"viewer-{uuid.uuid4().hex}"
            self.sequence, self._next_display = 0, 0.0
            self._seen.clear()
            self.completed = False
            self.current = (
                self.source.samples[0]
                if self.source
                else PoseSample(
                    0,
                    0.0,
                    (0.0, 0.0, 1.0),
                    (0.0, 0.0, 0.0),
                    (1.0, 0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                    "IDEAL_BENCHMARK",
                )
            )
            self._origin = time.monotonic()
            self.journal = RunJournal(
                root=ROOT,
                output_root=self.args.output_root,
                run_id=self.run_id,
                mode="REPLAY" if self.source else "LIVE_TRUTH_BENCHMARK",
            )
            self.journal.manifest.update(
                input_artifact_sha256=self.source.sha256 if self.source else None,
                input_artifact_path=str(self.source.path) if self.source else None,
                duration_s=self.args.duration,
                attitude_step=self.args.attitude_step,
                benchmark_only=True,
                position_missing=not bool(self.current.position_enu_m),
            )
            try:
                if self.recompute_enabled:
                    from visualization.monitor_replay import SensorMonitorReplay

                    self.monitor_replay = SensorMonitorReplay(
                        self.source.path.parent, self.journal.path
                    )
                    self.monitor_replay.advance_to(self.current.sim_time_s)
                    self.journal.manifest.update(
                        mode="MONITOR_REPLAY",
                        benchmark_only=False,
                        monitor_scope="RECORDED_SENSORS_RECOMPUTED_NO_LIVE_PRIMARY_OR_PLANT",
                        sensor_inputs=self.monitor_replay.input_sha256,
                    )
                print(
                    json.dumps({"run_id": self.run_id, "output": str(self.journal.path)}),
                    flush=True,
                )
                self.publish()
                self.wait_boundary(0.0)
                if self.source:
                    for sample in self.source.samples:
                        self.wait_boundary(sample.sim_time_s)
                        if self.monitor_replay is not None:
                            self.monitor_replay.advance_to(sample.sim_time_s)
                        self.accept(sample)
                else:
                    run_live_benchmark(
                        on_sample=self.accept,
                        duration_s=self.args.duration,
                        attitude_step=self.args.attitude_step,
                    )
                self.completed = True
                self.finish_journal("COMPLETED")
                self.journal = None
                self.publish()
                if self.args.once:
                    break
                while not self.stop.wait(0.01):
                    self.commands()
                    if time.monotonic() - self._heartbeat >= 0.1:
                        self.publish()
            except ResetRun:
                if self.journal is not None:
                    self.finish_journal("RESET_ABORTED", "explicit reset ended this run")
            except KeyboardInterrupt:
                if self.journal is not None:
                    self.finish_journal("INTERRUPTED", "operator interrupted")
                raise
            except Exception as error:
                if self.journal is not None:
                    self.finish_journal("FAILED", str(error))
                raise
            finally:
                if self.monitor_replay is not None:
                    self.monitor_replay.close()
                self.monitor_replay = None
                self.journal = None

    def finish_journal(self, status, reason=""):
        if self.monitor_replay is not None:
            self.journal.manifest["heading_monitor_recompute"] = self.monitor_replay.close()
        self.journal.finish(status, reason)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    export = sub.add_parser("export", help="convert a read-only artifact to viewer JSONL")
    export.add_argument("source", type=Path)
    export.add_argument("destination", type=Path)
    export.add_argument("--rate", type=float, default=50.0)
    serve = sub.add_parser("serve", help="replay an artifact or stream the live truth benchmark")
    serve.add_argument("--source", type=Path, help="omit to run the real Python plant")
    serve.add_argument("--port", type=int, default=5057)
    serve.add_argument("--autoplay", action="store_true")
    serve.add_argument("--duration", type=float, default=10.0)
    serve.add_argument("--attitude-step", action="store_true")
    serve.add_argument("--once", action="store_true", help="exit after one completed run")
    serve.add_argument(
        "--monitor-recompute",
        action="store_true",
        help="recompute V5 monitoring from recorded sensors; aircraft trajectory stays read-only",
    )
    serve.add_argument(
        "--playback-rate",
        type=float,
        default=1.0,
        help="recording speed 0.25..4; does not change stored timestamps",
    )
    serve.add_argument("--output-root", type=Path, default=ROOT / "results/autonomy/viewer")
    args = parser.parse_args()
    if args.command == "export":
        source = load_replay(args.source)
        count = export_replay(source, args.destination, rate_hz=args.rate)
        print(json.dumps({"samples": count, "source_sha256": source.sha256}))
        return
    server = DisplayServer(port=args.port)
    server.start()
    print(f"Viewer listening at 127.0.0.1:{server.port}; Ctrl+C stops.", flush=True)
    try:
        ViewerSession(args, server).run()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
