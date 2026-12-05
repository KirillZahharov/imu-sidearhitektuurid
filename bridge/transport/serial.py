"""Jadapordi vastuvõtumoodul: ESP-NOW vastuvõtja või anduri USB-võrdluskanal."""

from __future__ import annotations

import time
from typing import Iterator

from bridge.transport import TimestampedPacket, bp


class SerialTransport:
    def __init__(self, port: str, *, baud: int = 921600, source: str = "radio") -> None:
        self.port_name = port
        self.baud = baud
        self.source = source
        self._ser = None
        self.extractor = bp.FrameExtractor()

    def open(self) -> None:
        import serial

        ser = serial.Serial()
        ser.port = self.port_name
        ser.baudrate = self.baud
        # Lühike ooteaeg: read() naaseb kiiresti ja saabumisaeg vastab
        # paketi tegelikule saabumisele, mitte mitme paketi kogumile.
        ser.timeout = 0.001
        # DTR/RTS madalaks enne avamist, muidu Windows taaskäivitab plaadi.
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.reset_input_buffer()
        self._ser = ser

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def read_packets(self) -> Iterator[TimestampedPacket]:
        """Annab pakette nende saabumise järjekorras, kuni port suletakse."""
        if self._ser is None:
            raise RuntimeError("port ei ole avatud")
        while True:
            chunk = self._ser.read(256)
            if not chunk:
                continue
            t_recv = time.time_ns()  # saabumisaeg kohe pärast lugemist
            for pkt in self.extractor.feed(chunk):
                yield TimestampedPacket(pkt=pkt, t_pc_recv_ns=t_recv, source=self.source)

    @property
    def stats(self) -> dict:
        return self.extractor.stats
