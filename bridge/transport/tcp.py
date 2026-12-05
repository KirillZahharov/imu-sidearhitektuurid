"""TCP vastuvõtumoodul.

Sild on TCP-server, mõlemad andurid ühenduvad sellega kliendina. TCP-voos
puuduvad paketi piirid, seetõttu on igal kliendil oma FrameExtractor.
Ühenduse katkemisel ootab sild uut ühendust sama katse jooksul.
"""

from __future__ import annotations

import selectors
import socket
import time
from typing import Iterator

from bridge.transport import TimestampedPacket, bp


class TcpTransport:
    def __init__(self, port: int, *, source: str = "radio") -> None:
        self.port = port
        self.port_name = f"tcp:{port}"
        self.baud = None
        self.source = source
        self._listen_sock: socket.socket | None = None
        self._sel: selectors.BaseSelector | None = None
        self._clients: dict[socket.socket, bp.FrameExtractor] = {}
        # Suletud ühenduste loendurid, et kogu katse statistika säiliks.
        self._closed_totals = {"frames_ok": 0, "frames_bad_crc": 0, "bytes_discarded": 0}
        self.extractor = bp.FrameExtractor()  # ühtse liidese jaoks
        self.reconnects = 0

    def open(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self.port))
        srv.listen(8)
        srv.setblocking(False)
        self._listen_sock = srv
        self._sel = selectors.DefaultSelector()
        self._sel.register(srv, selectors.EVENT_READ)
        self._clients = {}

    def close(self) -> None:
        for conn in list(self._clients):
            self._drop_client(conn, count_reconnect=False)
        if self._sel is not None:
            if self._listen_sock is not None:
                try:
                    self._sel.unregister(self._listen_sock)
                except (KeyError, ValueError):
                    pass
            self._sel.close()
            self._sel = None
        if self._listen_sock is not None:
            self._listen_sock.close()
            self._listen_sock = None

    def _accept_one(self) -> None:
        try:
            conn, addr = self._listen_sock.accept()
        except OSError:
            return
        conn.setblocking(False)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # Nagle'i algoritm välja
        self._clients[conn] = bp.FrameExtractor()
        self._sel.register(conn, selectors.EVENT_READ)
        print(f"[tcp] andur ühendus: {addr[0]}:{addr[1]} (kliente {len(self._clients)})")

    def _drop_client(self, conn: socket.socket, *, count_reconnect: bool = True) -> None:
        ex = self._clients.pop(conn, None)
        if ex is not None:
            for k, v in ex.stats.items():
                self._closed_totals[k] += v
        try:
            self._sel.unregister(conn)
        except (KeyError, ValueError):
            pass
        try:
            conn.close()
        except OSError:
            pass
        if count_reconnect:
            self.reconnects += 1
            print(f"[tcp] andur katkestas ühenduse ({self.reconnects}), ootan uut ühendust")

    def read_packets(self) -> Iterator[TimestampedPacket]:
        if self._listen_sock is None or self._sel is None:
            raise RuntimeError("TCP-server ei ole avatud")
        while True:
            for key, _mask in self._sel.select(timeout=0.5):
                sock = key.fileobj
                if sock is self._listen_sock:
                    self._accept_one()
                    continue
                try:
                    chunk = sock.recv(256)
                except (BlockingIOError, InterruptedError):
                    continue
                except OSError:
                    chunk = b""
                if not chunk:
                    self._drop_client(sock)
                    continue
                t_recv = time.time_ns()
                extractor = self._clients.get(sock)
                if extractor is None:
                    continue
                for pkt in extractor.feed(chunk):
                    yield TimestampedPacket(pkt=pkt, t_pc_recv_ns=t_recv, source=self.source)

    @property
    def stats(self) -> dict:
        stats = dict(self._closed_totals)
        for ex in self._clients.values():
            for k, v in ex.stats.items():
                stats[k] += v
        stats["tcp_reconnects"] = self.reconnects
        return stats
