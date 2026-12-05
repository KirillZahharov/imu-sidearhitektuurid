"""Robotile saadetavate väärtuste filtrid (lõputöö punkt 3.4.3).

Filtreid rakendatakse ainult olekufaili kirjutatavatele väärtustele;
logisse salvestatakse filtreerimata andmed.
"""

from __future__ import annotations

import statistics
from collections import deque


class RollingMedian:
    """Viie viimase väärtuse mediaan: üksik hüpe ei mõjuta tulemust."""

    def __init__(self, window: int = 5) -> None:
        self._buf: deque[float] = deque(maxlen=window)

    def push(self, value: float) -> float:
        self._buf.append(value)
        return statistics.median(self._buf)


class ElbowVelocityGate:
    """Küünarliigese nurga kiiruspiirang.

    Kui nurk muutuks kiiremini kui max_speed_deg_s, kasutatakse eelmist
    väärtust, kuid mitte rohkem kui max_reject_streak korda järjest.
    """

    def __init__(self, max_speed_deg_s: float = 500.0, max_reject_streak: int = 15) -> None:
        self._max_speed = max_speed_deg_s
        self._max_reject_streak = max_reject_streak
        self._last: float | None = None
        self._last_t_s: float | None = None
        self._reject_streak = 0

    def push(self, value: float, t_pc_recv_ns: int) -> float:
        t_s = t_pc_recv_ns / 1e9
        if self._last is None or self._last_t_s is None:
            self._last, self._last_t_s = value, t_s
            return value
        dt = t_s - self._last_t_s
        if dt <= 0:
            return self._last
        if abs(value - self._last) / dt > self._max_speed and self._reject_streak < self._max_reject_streak:
            self._reject_streak += 1
            return self._last
        self._reject_streak = 0
        self._last, self._last_t_s = value, t_s
        return self._last


class WristVelocityGate:
    """Randme asendi kiiruspiirang (sama põhimõte, piir m/s)."""

    def __init__(self, max_speed_m_s: float = 4.0, max_reject_streak: int = 15) -> None:
        self._max_speed = max_speed_m_s
        self._max_reject_streak = max_reject_streak
        self._last: tuple[float, float, float] | None = None
        self._last_t_s: float | None = None
        self._reject_streak = 0

    def push(self, x: float, y: float, z: float, t_pc_recv_ns: int) -> tuple[float, float, float]:
        t_s = t_pc_recv_ns / 1e9
        if self._last is None or self._last_t_s is None:
            self._last, self._last_t_s = (x, y, z), t_s
            return (x, y, z)
        dt = t_s - self._last_t_s
        if dt <= 0:
            return self._last
        dist = ((x - self._last[0]) ** 2 + (y - self._last[1]) ** 2 + (z - self._last[2]) ** 2) ** 0.5
        if dist / dt > self._max_speed and self._reject_streak < self._max_reject_streak:
            self._reject_streak += 1
            return self._last
        self._reject_streak = 0
        self._last, self._last_t_s = (x, y, z), t_s
        return self._last
