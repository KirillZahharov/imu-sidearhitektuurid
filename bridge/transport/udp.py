"""UDP vastuvõtumoodul: sild kuulab porti, andur saadab igas datagrammis ühe paketi."""

from __future__ import annotations

import socket
import time
from typing import Iterator

from bridge.transport import TimestampedPacket, bp


class UdpTransport:
    def __init__(self, port: int, *, source: str = "radio") -> None:
        self.port = port
        self.port_name = f"udp:{port}"
        self.baud = None
        self.source = source
        self._sock: socket.socket | None = None
        self.extractor = bp.FrameExtractor()  # ühtse liidese jaoks, UDP-s ei kasutata
        self.bad_crc = 0
        self.bad_size = 0

    def open(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))
        sock.settimeout(0.5)
        self._sock = sock

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def read_packets(self) -> Iterator[TimestampedPacket]:
        if self._sock is None:
            raise RuntimeError("UDP-pesa ei ole avatud")
        while True:
            try:
                data, _addr = self._sock.recvfrom(1024)
            except socket.timeout:
                continue
            t_recv = time.time_ns()
            if len(data) != bp.PACKET_SIZE:
                self.bad_size += 1
                continue
            try:
                pkt = bp.Packet.unpack(data, verify=True)
            except ValueError:
                self.bad_crc += 1
                continue
            yield TimestampedPacket(pkt=pkt, t_pc_recv_ns=t_recv, source=self.source)

    @property
    def stats(self) -> dict:
        return {"frames_bad_crc": self.bad_crc, "frames_bad_size": self.bad_size}
