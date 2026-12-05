"""Randme asend õla suhtes (otsekinemaatika kahe anduri järgi).

    küünarliiges = L1 * R_õlavars(e_õlavars)
    ranne        = küünarliiges + L2 * R_küünarvars(e_küünarvars)

L1 ja L2 on käe osade mõõdetud pikkused. Vektorid e_* (suund mööda käeosa
anduri koordinaatides) leitakse kalibreerimisel: käsi on sirge ja rippub
vertikaalselt alla, seega mõlemad käeosad on suunatud alla (0, 0, -1).
Õlg on koordinaatide alguspunktis, Z-telg on suunatud üles.
Randme asendit kasutatakse ainult roboti õlaliigese liigutamiseks.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from bridge.processing.quat import rotation_from_quat

WORLD_DOWN = np.array([0.0, 0.0, -1.0])


@dataclass
class ArmPositionSample:
    x: float
    y: float
    z: float
    calibrated: bool


class ArmPositionKinematics:
    SENSOR_UPPER = 1
    SENSOR_FOREARM = 2

    def __init__(self, length_upper_m: float, length_forearm_m: float) -> None:
        self._l1 = float(length_upper_m)
        self._l2 = float(length_forearm_m)
        self._r_upper: Rotation | None = None
        self._r_forearm: Rotation | None = None
        self._e_upper_local: np.ndarray | None = None
        self._e_forearm_local: np.ndarray | None = None

    def calibrate_reference(self) -> bool:
        """Praegune asend loetakse algasendiks (sirge käsi rippub alla)."""
        if self._r_upper is None or self._r_forearm is None:
            return False
        self._e_upper_local = self._r_upper.inv().apply(WORLD_DOWN)
        self._e_forearm_local = self._r_forearm.inv().apply(WORLD_DOWN)
        return True

    def update(self, sensor_id: int, qi: float, qj: float, qk: float, qr: float) -> ArmPositionSample | None:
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
        if self._e_upper_local is None or self._e_forearm_local is None:
            return ArmPositionSample(x=0.0, y=0.0, z=0.0, calibrated=False)

        pos_elbow = self._l1 * self._r_upper.apply(self._e_upper_local)
        pos_wrist = pos_elbow + self._l2 * self._r_forearm.apply(self._e_forearm_local)
        return ArmPositionSample(x=float(pos_wrist[0]), y=float(pos_wrist[1]),
                                 z=float(pos_wrist[2]), calibrated=True)
