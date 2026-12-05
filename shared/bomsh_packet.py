"""
bomsh_packet.py - andmepaketi lugemine arvutis (vaste failile bomsh_packet.h).

Pakett on 36 baiti ja kõigil sidearhitektuuridel sama.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Iterator

MAGIC = 0xB0
PACKET_SIZE = 36

# Little-endian, ilma joondamiseta (nagu __attribute__((packed)) C-s):
# magic, sensor_id, channel_id, flags, packet_id, t_sample_us, t_tx_us,
# qi, qj, qk, qr, battery_mv, seq_ch, crc8
_STRUCT = struct.Struct("<BBBBIIIffffHBB")
assert _STRUCT.size == PACKET_SIZE


class Channel(IntEnum):
    USB = 0
    ESPNOW = 1
    UDP = 2
    TCP = 3
    MQTT_Q0_LOCAL = 4
    MQTT_Q1_LOCAL = 5


FLAG_REPLAY = 1 << 0
FLAG_USB_MIRROR = 1 << 4


# CRC-8 (polünoom 0x07, algväärtus 0x00), arvutatakse tabeli abil.
def _build_crc8_table() -> list[int]:
    table = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


_CRC8_TABLE = _build_crc8_table()


def crc8(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc = _CRC8_TABLE[crc ^ byte]
    return crc


@dataclass(slots=True)
class Packet:
    """Üks orientatsiooni näit; väljad vastavad struktuurile bomsh_packet_t."""

    sensor_id: int
    channel_id: int
    flags: int
    packet_id: int
    t_sample_us: int
    t_tx_us: int
    qi: float
    qj: float
    qk: float
    qr: float
    battery_mv: int
    seq_ch: int

    @property
    def is_replay(self) -> bool:
        return bool(self.flags & FLAG_REPLAY)

    @property
    def device_processing_us(self) -> int:
        """Anduri töötlus: aeg näidu võtmisest saatmiseni (anduri kell)."""
        return (self.t_tx_us - self.t_sample_us) & 0xFFFFFFFF

    @property
    def channel_name(self) -> str:
        try:
            return Channel(self.channel_id).name
        except ValueError:
            return f"UNKNOWN_{self.channel_id}"

    @classmethod
    def unpack(cls, raw: bytes, *, verify: bool = True) -> "Packet":
        """Loeb 36 baiti. Vigase algusmärgi või kontrollsumma korral ValueError."""
        if len(raw) != PACKET_SIZE:
            raise ValueError(f"oodati {PACKET_SIZE} baiti, saadi {len(raw)}")

        (magic, sensor_id, channel_id, flags,
         packet_id, t_sample_us, t_tx_us,
         qi, qj, qk, qr,
         battery_mv, seq_ch, rx_crc) = _STRUCT.unpack(raw)

        if verify:
            if magic != MAGIC:
                raise ValueError(f"vale algusmärk 0x{magic:02X}")
            if crc8(raw[:-1]) != rx_crc:
                raise ValueError("vale kontrollsumma")

        return cls(
            sensor_id=sensor_id, channel_id=channel_id, flags=flags,
            packet_id=packet_id, t_sample_us=t_sample_us, t_tx_us=t_tx_us,
            qi=qi, qj=qj, qk=qk, qr=qr,
            battery_mv=battery_mv, seq_ch=seq_ch,
        )

    def as_row(self) -> dict:
        """Paketi väljad logi rea jaoks."""
        return {
            "sensor_id": self.sensor_id,
            "channel_id": self.channel_id,
            "channel_name": self.channel_name,
            "flags": self.flags,
            "packet_id": self.packet_id,
            "t_sample_us": self.t_sample_us,
            "t_tx_us": self.t_tx_us,
            "device_processing_us": self.device_processing_us,
            "qi": self.qi, "qj": self.qj, "qk": self.qk, "qr": self.qr,
            "battery_mv": self.battery_mv,
            "seq_ch": self.seq_ch,
            "is_replay": self.is_replay,
        }


class FrameExtractor:
    """Leiab baidivoost (USB, TCP) terviklikud 36-baidised paketid.

    Paketi algus leitakse algusmärgi järgi ja kinnitatakse kontrollsummaga.
    Vigase kontrollsummaga kohas nihutatakse otsingut ühe baidi võrra.
    UDP, ESP-NOW ja MQTT puhul annab paketi piirid transport ise.
    """

    __slots__ = ("_buf", "bytes_discarded", "frames_ok", "frames_bad_crc")

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bytes_discarded = 0
        self.frames_ok = 0
        self.frames_bad_crc = 0

    def feed(self, chunk: bytes) -> Iterator[Packet]:
        self._buf.extend(chunk)

        while True:
            idx = self._buf.find(MAGIC)
            if idx < 0:
                self.bytes_discarded += len(self._buf)
                self._buf.clear()
                return

            if idx > 0:
                self.bytes_discarded += idx
                del self._buf[:idx]

            if len(self._buf) < PACKET_SIZE:
                return

            candidate = bytes(self._buf[:PACKET_SIZE])
            if crc8(candidate[:-1]) == candidate[-1]:
                del self._buf[:PACKET_SIZE]
                self.frames_ok += 1
                yield Packet.unpack(candidate, verify=False)
            else:
                self.frames_bad_crc += 1
                self.bytes_discarded += 1
                del self._buf[:1]

    @property
    def stats(self) -> dict:
        return {
            "frames_ok": self.frames_ok,
            "frames_bad_crc": self.frames_bad_crc,
            "bytes_discarded": self.bytes_discarded,
        }
