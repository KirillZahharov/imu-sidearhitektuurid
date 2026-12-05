"""Pakettide töötlus: logi rea koostamine, küünarliigese nurk ja randme asend."""

from __future__ import annotations

from bridge.processing.arm_position import ArmPositionKinematics
from bridge.processing.elbow import ElbowKinematics
from bridge.transport import TimestampedPacket


def to_row(
    tpkt: TimestampedPacket,
    elbow: ElbowKinematics | None = None,
    arm: ArmPositionKinematics | None = None,
) -> dict:
    """Koostab paketist logi rea.

    Kui elbow või arm on antud, lisatakse reale küünarliigese nurk või
    randme asend. Need on None seni, kuni mõlemalt andurilt pole paketti saabunud.
    """
    row = tpkt.pkt.as_row()
    row["t_pc_recv_ns"] = tpkt.t_pc_recv_ns
    row["crc_ok"] = True  # vigase kontrollsummaga paketid on juba välja jäetud
    row["source"] = tpkt.source

    pkt = tpkt.pkt
    if elbow is not None:
        s = elbow.update(pkt.sensor_id, pkt.qi, pkt.qj, pkt.qk, pkt.qr)
        row["elbow_angle_deg"] = s.elbow_angle_deg if s else None
        row["elbow_calibrated"] = s.is_calibrated if s else False

    if arm is not None:
        a = arm.update(pkt.sensor_id, pkt.qi, pkt.qj, pkt.qk, pkt.qr)
        row["wrist_x"] = a.x if a else None
        row["wrist_y"] = a.y if a else None
        row["wrist_z"] = a.z if a else None
        row["arm_calibrated"] = a.calibrated if a else False

    return row
