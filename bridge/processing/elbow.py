"""Küünarliigese nurk kahe anduri orientatsioonist (lõputöö punkt 3.4.2).

Andur 1 on õlavarrel, andur 2 küünarvarrel.
  1. Suhteline pööre: q_rel = inverse(q_õlavars) * q_küünarvars
  2. Kalibreerimine: q_rel sirge käe asendis loetakse nulliks
  3. Nurk: pööre esitatakse telje ja nurgana (as_rotvec) ning sellest võetakse
     küünarliigese telje suunaline osa (skalaarkorrutis)
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from bridge.processing.quat import rotation_from_quat

# Küünarliigese telg küünarvarre anduri koordinaatides; määrati katseliselt
# küünarliigest eraldi painutades.
ELBOW_HINGE_AXIS_LOCAL = np.array([0.0, 0.0, 1.0])


@dataclass
class ElbowSample:
    elbow_angle_deg: float
    is_calibrated: bool


class ElbowKinematics:
    SENSOR_UPPER = 1
    SENSOR_FOREARM = 2

    def __init__(self, hinge_axis_local: np.ndarray = ELBOW_HINGE_AXIS_LOCAL) -> None:
        axis = np.asarray(hinge_axis_local, dtype=float)
        self._axis = axis / np.linalg.norm(axis)
        self._r_upper: Rotation | None = None
        self._r_forearm: Rotation | None = None
        self._r_zero_inv: Rotation | None = None  # suhteline pööre sirge käega, pööratud

    def update(self, sensor_id: int, qi: float, qj: float, qk: float, qr: float) -> ElbowSample | None:
        """Salvestab anduri uue orientatsiooni ja arvutab nurga.

        Arvutuses kasutatakse kummagi anduri viimast saabunud näitu.
        """
        r = rotation_from_quat(qi, qj, qk, qr)
        if r is None:
            return None
        if sensor_id == self.SENSOR_UPPER:
            self._r_upper = r
        elif sensor_id == self.SENSOR_FOREARM:
            self._r_forearm = r
        else:
            return None

        if self._r_upper is None or self._r_forearm is None:
            return None

        r_rel = self._r_upper.inv() * self._r_forearm
        r_delta = self._r_zero_inv * r_rel if self._r_zero_inv is not None else r_rel
        angle_deg = float(np.degrees(np.dot(r_delta.as_rotvec(), self._axis)))
        return ElbowSample(elbow_angle_deg=angle_deg, is_calibrated=self._r_zero_inv is not None)

    def calibrate(self) -> bool:
        """Praegune asend loetakse sirgeks käeks (0 kraadi)."""
        if self._r_upper is None or self._r_forearm is None:
            return False
        self._r_zero_inv = (self._r_upper.inv() * self._r_forearm).inv()
        return True
