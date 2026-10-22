"""Loopback TCP display service with one latest-state slot per producer.

Socket I/O only runs on worker threads. A slow/disconnected viewer cannot block
the numerical runner or grow an unbounded outgoing state queue.
"""

from __future__ import annotations

import queue
import socket
import threading
from contextlib import suppress
from dataclasses import dataclass
from typing import Any

from visualization.protocol import PacketDecoder, encode_packet


@dataclass(frozen=True, slots=True)
class IncomingCommand:
    message: dict[str, Any]
    replies: queue.Queue[bytes]


class DisplayServer:
    def __init__(self, *, host: str = "127.0.0.1", port: int = 5057) -> None:
        if host != "127.0.0.1":
            raise ValueError("viewer control is restricted to IPv4 loopback")
        self.commands: queue.Queue[IncomingCommand] = queue.Queue(maxsize=32)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest = b""
        self._revision = 0
        self._clients: set[socket.socket] = set()
        self._workers: list[threading.Thread] = []
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind((host, port))
        self.port = int(self._listener.getsockname()[1])
        self._listener.listen(4)
        self._listener.settimeout(0.1)
        self._acceptor = threading.Thread(target=self._accept, daemon=True)

    def start(self) -> None:
        self._acceptor.start()

    def publish(self, message: dict[str, Any]) -> None:
        packet = encode_packet(message)
        with self._lock:
            self._revision += 1
            self._latest = packet

    def close(self) -> None:
        self._stop.set()
        self._listener.close()
        with self._lock:
            clients = tuple(self._clients)
        for client in clients:
            with suppress(OSError):
                client.shutdown(socket.SHUT_RDWR)
            client.close()
        self._acceptor.join(timeout=1)
        for worker in self._workers:
            worker.join(timeout=0.2)

    @staticmethod
    def reply(command: IncomingCommand, message: dict[str, Any]) -> None:
        with suppress(queue.Full):
            command.replies.put_nowait(encode_packet(message))

    def _accept(self) -> None:
        while not self._stop.is_set():
            try:
                client, _ = self._listener.accept()
            except TimeoutError:
                continue
            except OSError:
                break
            client.settimeout(0.02)
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                if len(self._clients) >= 4:
                    client.close()
                    continue
                self._clients.add(client)
            worker = threading.Thread(target=self._client, args=(client,), daemon=True)
            self._workers = [thread for thread in self._workers if thread.is_alive()]
            self._workers.append(worker)
            worker.start()

    def _client(self, client: socket.socket) -> None:
        decoder = PacketDecoder()
        replies: queue.Queue[bytes] = queue.Queue(maxsize=32)
        revision = -1
        try:
            while not self._stop.is_set():
                while not replies.empty():
                    client.sendall(replies.get_nowait())
                with self._lock:
                    latest, current_revision = self._latest, self._revision
                if latest and current_revision != revision:
                    client.sendall(latest)
                    revision = current_revision
                try:
                    data = client.recv(4096)
                except TimeoutError:
                    continue
                if not data:
                    break
                for message in decoder.feed(data):
                    try:
                        self.commands.put_nowait(IncomingCommand(message, replies))
                    except queue.Full:
                        replies.put_nowait(encode_packet({
                            "kind": "ack", "accepted": False, "reason": "command queue full",
                            "request_id": message.get("request_id", ""),
                        }))
        except (OSError, ValueError, queue.Full):
            pass
        finally:
            with self._lock:
                self._clients.discard(client)
            client.close()
