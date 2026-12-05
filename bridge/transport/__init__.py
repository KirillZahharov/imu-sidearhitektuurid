"""Silla vastuvõtumoodulid: jadaport, UDP, TCP ja MQTT.

Kõik moodulid annavad välja TimestampedPacket-objekte ühesuguse liidesega:
open(), close(), read_packets(), stats.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "shared"))
import bomsh_packet as bp  # noqa: E402


class TimestampedPacket(NamedTuple):
    """Kehtiv pakett koos arvuti kella järgi märgitud saabumisajaga."""
    pkt: bp.Packet
    t_pc_recv_ns: int
    source: str  # "usb" (USB-võrdluskanal) või "radio" (võrreldav sidearhitektuur)
