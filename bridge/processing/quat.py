"""Ühine abifunktsioon kvaternioonist pöörde loomiseks."""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def rotation_from_quat(qi: float, qj: float, qk: float, qr: float) -> Rotation | None:
    """Pakett hoiab kvaterniooni järjekorras (x, y, z, w), mida from_quat ootab.

    Nullkvaternioon (0, 0, 0, 0) jäetakse vahele, sest sellest ei saa pööret
    moodustada; andur saatis seda harva.
    """
    if float(np.linalg.norm([qi, qj, qk, qr])) < 1e-6:
        return None
    return Rotation.from_quat([qi, qj, qk, qr])
