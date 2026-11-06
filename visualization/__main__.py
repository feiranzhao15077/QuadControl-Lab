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


class ResetRun(KeyboardInterrupt):
    """Operator reset interrupts a numerical run; it is not a flight failure."""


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
        self.live_case = getattr(args, "live_mission", None)
        self.rolling_straight = bool(getattr(args, "rolling_straight", False))
        self.curve_speed_100 = bool(getattr(args, "curve_speed_100", False))
        self.async_rolling = bool(getattr(args, "async_rolling", False))
        if self.async_rolling and not self.curve_speed_100:
            raise ValueError("Async rolling requires the 1.0 m/s preset")
        self.prepared_inertia = bool(getattr(args, "prepared_inertia", False)) or self.async_rolling
        self.reuse_depth_crosses = bool(getattr(args, "reuse_depth_crosses", False)) or self.prepared_inertia
        self.prepared_state_imu = bool(getattr(args, "prepared_state_imu", False)) or self.reuse_depth_crosses
        if self.prepared_state_imu and not self.curve_speed_100:
            raise ValueError("Prepared state/IMU execution requires the 1.0 m/s preset")
        self.rolling_curve = bool(getattr(args, "rolling_curve", False)) or self.curve_speed_100
        if self.curve_speed_100 and (getattr(args, "rolling_curve", False)
                                     or self.live_case != "forest_l1_medium"):
            raise ValueError("The 1.0 m/s preset requires an explicit L1 live mission")
        if self.rolling_straight and self.rolling_curve:
            raise ValueError("Choose a single rolling mode")
        self.screened_clearance = (getattr(args, "screened_clearance", False)
                                   or self.rolling_straight or self.rolling_curve)
        if self.screened_clearance and not self.live_case:
            raise ValueError("Screened clearance requires an explicit live mission")
        self.live_flight = None
        self._pending_flight = None
        self._mission_started = False
        self.terminal_state = "COMPLETED"
        self.terminal_reason = ""
        if self.live_case and (self.source or self.recompute_enabled or args.attitude_step):
            raise ValueError("Live mission cannot be combined with replay or attitude benchmark")
        if self.recompute_enabled and (
            self.source is None or self.source.path.name != "trajectory.csv"
        ):
            raise ValueError("Monitor recompute requires the original recorded trajectory.csv")
        if not 0.25 <= self.playback_rate <= 4 or (self.source is None and self.playback_rate != 1):
            raise ValueError("Playback rate must be 0.25..4 and applies only to recordings")

    def publish(self) -> None:
        if self.current is None:
            if self.completed and self.live_case:
                message = {
                    "schema": SCHEMA, "kind": "run_status", "run_id": self.run_id,
                    "mode": "LIVE_ESTIMATED_AUTONOMY", "playback_state": "FAILED",
                    "reason": self.terminal_reason[:1000],
                }
                if self.live_flight is not None:
                    message.update(mission_task=self.live_flight.task_display(False),
                                   mission_task_valid=True)
                    if self.rolling_straight or self.rolling_curve:
                        message.update(rolling_planner=self.live_flight.rolling_display(0),
                                       rolling_planner_valid=True)
                self.server.publish(message)
                self._heartbeat = time.monotonic()
            return
        self.sequence += 1
        state = self.terminal_state if self.completed else "PAUSED" if self.paused else "RUNNING"
        label = (
            str(self.source.path) if self.source else "LIVE / " + self.live_case
            if self.live_case else "LIVE / FIXED ATTITUDE BENCHMARK"
        )
        message = self.current.frame(
            run_id=self.run_id,
            sequence=self.sequence,
            source_sha256=self.source.sha256 if self.source else self._configuration_hash,
            source_label=label,
            playback_state=state,
            mode="MONITOR_REPLAY"
            if self.monitor_replay is not None
            else "LIVE_ESTIMATED_AUTONOMY"
            if self.live_case
            else "REPLAY"
            if self.source
            else "LIVE_TRUTH_BENCHMARK",
            run_reason=self.terminal_reason,
        )
        if self.monitor_replay is not None:
            message["heading_monitor"] = self.monitor_replay.snapshot(self.current.sim_time_s)
        elif self.source is not None and self.source.monitor is not None:
            message["heading_monitor"] = self.source.monitor.at(self.current.sim_time_s)
        if "heading_monitor" in message:
            message["heading_monitor_valid"] = message["heading_monitor"] is not None
        if self.live_flight is not None:
            message.update(mission_task=self.live_flight.task_display(self.can_edit_task()),
                           mission_task_valid=True)
            if self.rolling_straight or self.rolling_curve:
                message.update(
                    rolling_planner=self.live_flight.rolling_display(self.current.sim_time_s),
                    rolling_planner_valid=True,
                )
        self.server.publish(message)
        self._heartbeat = time.monotonic()

    def can_edit_task(self):
        return bool(
            self.live_case and not getattr(self, "rolling_straight", False)
            and not getattr(self, "rolling_curve", False)
            and self.live_flight is not None and self.current is not None
            and self.current.state_index == 1 and self.current.mission_state == "READY"
            and self.paused and not self.completed and not self._mission_started
        )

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
                and action in ("play", "pause", "reset", "rebuild_monitor", "set_mission")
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
                if getattr(self, "live_case", None):
                    self._mission_started = True
                self._origin = (
                    time.monotonic()
                    - (self.current.sim_time_s if self.current else 0) / self.playback_rate
                )
            elif valid and action == "pause":
                self.paused = True
            elif valid and action == "set_mission":
                if not self.can_edit_task():
                    ack.update(
                        accepted=False, reason="TASK_LOCKED: reset to a fresh paused run first"
                    )
                elif message.get("expected_task_sha256") != self.live_flight.task.sha256:
                    ack.update(accepted=False, reason="TASK_CHANGED: refresh the active task")
                else:
                    try:
                        from visualization.live_autonomy import LiveAutonomyFlight

                        task = self.live_flight.validate_task(message.get("mission"))
                        self._pending_flight = LiveAutonomyFlight(
                            self.live_case, screened_clearance=self.screened_clearance,
                            mission_task=task, source_request_id=request_id,
                        )
                        ack.update(outcome="QUEUED_NEW_PRESTART_RUN", task_sha256=task.sha256,
                                   reason="Task selected; awaiting the new paused physical run")
                    except (ValueError, TypeError) as error:
                        ack.update(accepted=False, reason=str(error))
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
                submitted = {}
                if action == "set_mission":
                    raw_task = json.dumps(message.get("mission"), sort_keys=True, allow_nan=True)
                    submitted = {
                        "submitted_task_json": raw_task[:4096],
                        "submitted_task_sha256": hashlib.sha256(raw_task.encode()).hexdigest(),
                    }
                self.journal.event(
                    {
                        "sim_time_s": self.current.sim_time_s if self.current else 0,
                        "action": action,
                        **submitted,
                        **ack,
                    }
                )
            if valid and action == "reset":
                self.paused = True
                raise ResetRun("explicit Viewer reset ended the numerical run")
            if valid and action == "set_mission" and ack["accepted"]:
                self.paused = True
                raise ResetRun("prestart operator task replacement ended this run")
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
        if self.live_case and self.journal.count == 0:
            self.journal.manifest["position_missing"] = not bool(sample.position_enu_m)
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
        if self.live_case:
            from visualization.live_autonomy import LiveAutonomyFlight

            if self.curve_speed_100:
                self.live_flight = LiveAutonomyFlight(
                    self.live_case, curve_speed_100=True, prepared_state_imu=self.prepared_state_imu,
                    reuse_depth_crosses=self.reuse_depth_crosses,
                    prepared_inertia=self.prepared_inertia, async_rolling=self.async_rolling)
            elif self.rolling_curve:
                self.live_flight = LiveAutonomyFlight(self.live_case, rolling_curve=True)
            elif self.rolling_straight:
                self.live_flight = LiveAutonomyFlight(self.live_case, rolling_straight=True)
            elif self.screened_clearance:
                self.live_flight = LiveAutonomyFlight(self.live_case, screened_clearance=True)
            else:
                self.live_flight = LiveAutonomyFlight(self.live_case)
            self._configuration_hash = self.live_flight.configuration_sha256
        while not self.stop.is_set():
            self.run_id = f"viewer-{uuid.uuid4().hex}"
            self.sequence, self._next_display = 0, 0.0
            self._seen.clear()
            self.completed = False
            self._mission_started = not self.paused
            if self.live_flight is not None:
                self._configuration_hash = self.live_flight.configuration_sha256
                self.live_flight.mission = None
            self.terminal_state, self.terminal_reason = "COMPLETED", ""
            self.current = (
                self.source.samples[0]
                if self.source
                else None
                if self.live_case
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
                mode="REPLAY" if self.source else "LIVE_ESTIMATED_AUTONOMY"
                if self.live_case else "LIVE_TRUTH_BENCHMARK",
            )
            self.journal.manifest.update(
                input_artifact_sha256=self.source.sha256 if self.source else None,
                input_artifact_path=str(self.source.path) if self.source else None,
                duration_s=self.args.duration,
                attitude_step=self.args.attitude_step,
                benchmark_only=not bool(self.live_case),
                position_missing=self.current is None or not bool(self.current.position_enu_m),
            )
            if self.live_case:
                self.journal.manifest.update(
                    duration_s=None,
                    live_mission_case=self.live_case,
                    clearance_execution="SCREENED_EXACT_CLEARANCE_V1"
                    if self.screened_clearance else "LEGACY_DENSE_EXACT",
                    configuration_sha256=self._configuration_hash,
                    simulation_clock_authority="FORMAL_PYTHON_PLANT",
                    pause_semantics="HOLD_AT_COMMITTED_BOUNDARY_NO_WALL_TIME_SENSOR_AGING",
                    reset_semantics="INTERRUPT_NUMERICAL_RUN_AND_CREATE_FRESH_PAUSED_RUN",
                    mission_task=self.live_flight.task_display(False),
                    rolling_straight=self.rolling_straight,
                    rolling_curve=self.rolling_curve,
                    curve_speed_100=self.curve_speed_100,
                    async_rolling=self.async_rolling,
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
                if not self.live_case:
                    self.wait_boundary(0.0)
                if self.live_case:
                    # First frame is the real first 1 ms commit; no fabricated preview pose.
                    result = self.live_flight.run(
                        on_sample=self.accept, output_folder=self.journal.path / "flight"
                    )
                    if self.current is None and result["status"] == "COMPLETED":
                        result = {
                            **result, "status": "FAILED", "reason": "No plant state committed"
                        }
                    self.journal.manifest["live_flight_result"] = result
                    self.terminal_state = (
                        "COMPLETED" if result["status"] == "COMPLETED" else "FAILED"
                    )
                    self.terminal_reason = result.get("reason", "")
                elif self.source:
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
                self.finish_journal(self.terminal_state, self.terminal_reason)
                self.journal = None
                self.publish()
                if self.args.once:
                    break
                while not self.stop.wait(0.01):
                    self.commands()
                    if time.monotonic() - self._heartbeat >= 0.1:
                        self.publish()
            except ResetRun as error:
                if self.journal is not None:
                    self.finish_journal("RESET_ABORTED", str(error))
                if self._pending_flight is not None:
                    self.live_flight = self._pending_flight
                    self._pending_flight = None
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
    serve = sub.add_parser("serve", help="replay an artifact or stream a running Python flight")
    serve.add_argument("--source", type=Path, help="omit to run the real Python plant")
    serve.add_argument("--port", type=int, default=5057)
    serve.add_argument("--autoplay", action="store_true")
    serve.add_argument("--duration", type=float, default=10.0)
    serve.add_argument("--attitude-step", action="store_true")
    serve.add_argument("--once", action="store_true", help="exit after one terminal run")
    serve.add_argument(
        "--live-mission", choices=("forest_l2_medium", "forest_l1_medium"),
        help="run the guarded estimated L2 forest mission, not an artifact replay",
    )
    serve.add_argument("--screened-clearance", action="store_true",
                       help="opt in to the conservative exact-minimum clearance broad phase")
    rolling = serve.add_mutually_exclusive_group()
    rolling.add_argument("--rolling-straight", action="store_true",
                         help="preset-only .15 m/s collinear rolling; requires live mission")
    rolling.add_argument("--rolling-curve", action="store_true",
                         help="preset-only .15 m/s curve and collinear joins; requires live mission")
    rolling.add_argument("--curve-speed-100", action="store_true",
                         help="original-start L1 near-1 m/s preset; requires explicit L1 live mission")
    serve.add_argument("--prepared-state-imu", action="store_true",
                       help="reuse immutable stage validation and owned IMU buffers in the 1.0 m/s preset")
    serve.add_argument("--reuse-depth-crosses", action="store_true",
                       help="reuse directed plane crosses; requires near-1 m/s mode and includes prepared state/IMU")
    serve.add_argument("--prepared-inertia", action="store_true",
                       help="admit diagonal inertia division; includes depth reuse and prepared state/IMU")
    serve.add_argument("--async-rolling", action="store_true",
                       help="future-join preset; requires near-1 m/s; includes prepared inertia")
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
        session = ViewerSession(args, server)
        session.run()
        if session.completed and session.terminal_state == "FAILED":
            raise SystemExit(1)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
