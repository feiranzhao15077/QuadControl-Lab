"""Owned bounded JSONL process; the actor transfers immutable record snapshots."""

import json
import multiprocessing as mp
import os
import pickle
import queue
import struct
import threading
import time
from pathlib import Path

MODEL = "PROCESS_HEADING_SHADOW_JSONL_V1"
HEADER = struct.Struct("<QB")
FILES = ("heading-reference.jsonl", "heading-shadow.jsonl")


def validate_logging(config):
    if (
        set(config)
        != {"model", "capacity", "maximum_record_bytes", "close_timeout_s", "worker_fault"}
        or config["model"] != MODEL
    ):
        raise ValueError("Unknown shadow logging configuration")
    if type(config["capacity"]) is not int or not 1 <= config["capacity"] <= 256:
        raise ValueError("Shadow log capacity must be in [1,256]")
    if (
        type(config["maximum_record_bytes"]) is not int
        or not 1024 <= config["maximum_record_bytes"] <= 65536
    ):
        raise ValueError("Invalid maximum shadow log record size")
    if (
        type(config["close_timeout_s"]) not in (float, int)
        or not 0 < config["close_timeout_s"] <= 0.5
    ):
        raise ValueError("Invalid shadow log close timeout")
    fault = config["worker_fault"]
    if (
        fault is not None
        and fault != {"kind": "CRASH"}
        and not (
            isinstance(fault, dict)
            and set(fault) == {"kind", "seconds"}
            and fault["kind"] == "DELAY"
            and type(fault["seconds"]) in (float, int)
            and 0 < fault["seconds"] <= 10
        )
    ):
        raise ValueError("Invalid shadow logger fault injection")


def logger_loop(reader, slots, written, failed, ready, folder, config):
    streams = []
    try:
        for name in FILES:
            streams.append((Path(folder) / name).open("x", encoding="utf-8"))
        ready.set()
        if config["worker_fault"] == {"kind": "CRASH"}:
            os._exit(23)  # Only this explicitly injected, owned logger.
        expected = 1
        while True:
            frame = reader.recv_bytes(config["maximum_record_bytes"] + HEADER.size)
            if not frame:
                return
            sequence, channel = HEADER.unpack_from(frame)
            if sequence != expected or channel not in (0, 1):
                raise ValueError("Shadow log sequence/channel mismatch")
            fault = config["worker_fault"]
            if fault is not None:
                time.sleep(fault["seconds"])
            record = pickle.loads(frame[HEADER.size :])
            if not isinstance(record, dict):
                raise ValueError("Shadow log record must be a dictionary")
            streams[channel].write(json.dumps(record, allow_nan=False) + "\n")
            streams[channel].flush()
            written.value = sequence
            expected += 1
            slots.release()
    except Exception as error:
        failed.value = 1
        (Path(folder) / "shadow-log-error.txt").write_text(repr(error), encoding="utf-8")
    finally:
        ready.set()
        for stream in streams:
            stream.close()
        reader.close()


class RecordTrace:
    def __init__(self, owner, channel):
        self.owner, self.channel = owner, channel

    def write_record(self, record):
        self.owner.submit(self.channel, record)

    def flush(self):
        self.owner.check()  # Durability is asynchronous; final drain is explicit.

    def close(self):
        pass  # Both traces share the owner's single bounded close/drain operation.


class ProcessShadowLog:
    def __init__(self, folder, config, *, worker_target=logger_loop):
        validate_logging(config)
        self.config = dict(config)
        context = mp.get_context("spawn")
        reader, self.writer = context.Pipe(duplex=False)
        self.slots = context.BoundedSemaphore(config["capacity"])
        self.written = context.RawValue("Q", 0)
        self.failed = context.RawValue("i", 0)
        self.ready = context.Event()
        self.process = context.Process(
            target=worker_target,
            args=(
                reader,
                self.slots,
                self.written,
                self.failed,
                self.ready,
                str(folder),
                self.config,
            ),
            daemon=True,
        )
        self.pending = queue.Queue(maxsize=config["capacity"])
        self.transport_stop = threading.Event()
        self.sender_error = None
        self.submitted = self.maximum_pending = 0
        self.closed, self.cleanup = False, None
        self.process.start()
        reader.close()  # A dead child must break the sender's pipe, not leave it blocked.
        self.pid = self.process.pid
        self.sender = threading.Thread(target=self._send, daemon=True)
        self.sender.start()
        try:
            if not self.ready.wait(5.0):
                raise RuntimeError("Shadow logger did not become ready")
            self.check()
        except Exception:
            self.close()
            raise
        self.reference, self.shadow = RecordTrace(self, 0), RecordTrace(self, 1)

    def _send(self):
        try:
            while True:
                try:
                    job = self.pending.get(timeout=0.05)
                except queue.Empty:
                    if self.transport_stop.is_set():
                        return
                    continue
                if job is None:
                    self.writer.send_bytes(b"")
                    return
                sequence, channel, payload = job
                self.writer.send_bytes(HEADER.pack(sequence, channel) + payload)
        except Exception as error:
            self.sender_error = repr(error)

    def check(self):
        if self.closed or self.failed.value or self.sender_error or not self.process.is_alive():
            raise RuntimeError("Owned shadow logger unavailable")

    def submit(self, channel, record):
        self.check()
        if channel not in (0, 1) or not isinstance(record, dict):
            raise ValueError("Invalid shadow log channel/record")
        payload = pickle.dumps(record, protocol=5)
        if len(payload) > self.config["maximum_record_bytes"]:
            raise ValueError("Shadow log record exceeds declared size")
        if not self.slots.acquire(block=False):
            raise RuntimeError("Bounded shadow log backlog exhausted")
        sequence = self.submitted + 1
        try:
            self.pending.put_nowait((sequence, channel, payload))
        except Exception:
            self.slots.release()
            raise
        self.submitted = sequence
        self.maximum_pending = max(self.maximum_pending, sequence - self.written.value)

    def close(self):
        if self.closed:
            return self.cleanup
        started = time.perf_counter()
        self.closed = True
        sentinel_sent = False
        try:
            self.pending.put(None, timeout=min(0.1, self.config["close_timeout_s"]))
            sentinel_sent = True
        except queue.Full:
            pass
        self.process.join(
            timeout=max(0.0, self.config["close_timeout_s"] - (time.perf_counter() - started))
        )
        terminated = self.process.is_alive()
        if terminated:
            self.process.terminate()
            self.process.join(timeout=0.2)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=0.2)
        reaped, exitcode = not self.process.is_alive(), self.process.exitcode
        self.transport_stop.set()
        self.sender.join(timeout=0.2)
        sender_reaped = not self.sender.is_alive()
        if sender_reaped:
            self.writer.close()
        self.cleanup = {
            "model": MODEL,
            "logger_pid": self.pid,
            "actor_pid": os.getpid(),
            "submitted": self.submitted,
            "written": self.written.value,
            "maximum_pending_records": self.maximum_pending,
            "capacity": self.config["capacity"],
            "worker_reaped": reaped,
            "sender_reaped": sender_reaped,
            "terminated": terminated,
            "exitcode": exitcode,
            "sender_error": self.sender_error,
            "worker_error": bool(self.failed.value),
            "drained": sentinel_sent
            and reaped
            and exitcode == 0
            and not terminated
            and not self.failed.value
            and not self.sender_error
            and self.written.value == self.submitted,
            "close_wall_s": time.perf_counter() - started,
        }
        if reaped:
            self.process.close()
        return self.cleanup


def write_record(trace, record):
    if hasattr(trace, "write_record"):
        trace.write_record(record)
    else:
        trace.write(json.dumps(record) + "\n")
    trace.flush()
