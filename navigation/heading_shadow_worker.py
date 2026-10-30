"""One owned daemon process and bounded nonwaiting channels for shadow arithmetic."""

import multiprocessing as mp
import os
import queue
import threading
import time

from navigation.heading_shadow import compute_heading_window
from navigation.heading_shadow_transport import unpack_window


def worker_loop(inputs, outputs, config, fault, busy):
    while True:
        job = inputs.get()
        busy.set()
        if fault and fault["kind"] == "CRASH":
            os._exit(23)  # Only this explicitly injected, owned shadow worker.
        if fault and fault["kind"] == "DELAY":
            time.sleep(fault["seconds"])
        metadata = job["metadata"]
        try:
            if "packed_samples" in job:
                samples, references = unpack_window(job["packed_samples"], job["packed_references"])
            else:
                samples, references = job["samples"], job["references"]
            fit, elapsed = compute_heading_window(
                config, samples, references, metadata["window_start_s"]
            )
            result = {
                "metadata": metadata,
                "fit": fit,
                "evaluation_wall_s": elapsed,
                "error": None,
                "worker_pid": os.getpid(),
            }
        except Exception as error:
            result = {"metadata": metadata, "error": repr(error)}
        outputs.send(result)  # Only the child and receiver thread use framed IPC.
        busy.clear()


class ProcessWorker:
    def __init__(self, config, execution):
        context = mp.get_context("spawn")
        self.inputs = context.Queue(maxsize=1)
        self.output_reader, output_writer = context.Pipe(duplex=False)
        self.results = queue.Queue(maxsize=1)
        self.receiver_error = None
        self.busy_event = context.Event()
        self.process = context.Process(
            target=worker_loop,
            args=(self.inputs, output_writer, config, execution["worker_fault"], self.busy_event),
            daemon=True,
        )
        self.process.start()  # Preflight only, before the physical scheduler starts.
        output_writer.close()  # EOF must not depend on a parent-owned writer.
        self.pid = self.process.pid
        self.receiver = threading.Thread(target=self._receive, daemon=True)
        self.receiver.start()
        self.closed = False

    def _receive(self):
        try:
            while True:
                message = self.output_reader.recv()
                try:
                    self.results.put_nowait(message)
                except queue.Full:
                    self.receiver_error = "Unexpected result-slot overflow"
                    return
        except (EOFError, OSError):
            return
        except Exception as error:
            self.receiver_error = repr(error)

    def submit(self, job):
        self.inputs.put_nowait(job)

    def poll(self):
        try:
            return self.results.get_nowait()
        except queue.Empty:
            return None

    def alive(self):
        return self.process.is_alive()

    def exitcode(self):
        return self.process.exitcode

    def close(self, timeout):
        if self.closed:
            return {"worker_reaped": self.reaped}
        started = time.perf_counter()
        self.closed = True
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(timeout=timeout)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=timeout)
        reaped = not self.process.is_alive()
        self.inputs.cancel_join_thread()
        self.inputs.close()
        self.receiver.join(timeout=timeout)
        receiver_reaped = not self.receiver.is_alive()
        self.output_reader.close()
        if reaped:
            self.process.close()
        self.reaped = reaped
        return {
            "worker_reaped": reaped,
            "receiver_reaped": receiver_reaped,
            "receiver_error": self.receiver_error,
            "close_wall_s": time.perf_counter() - started,
        }
