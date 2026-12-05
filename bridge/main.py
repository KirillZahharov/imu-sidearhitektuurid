#!/usr/bin/env python3
"""
Sild: võtab vastu andurite paketid, lisab saabumisaja, arvutab käe asendi,
salvestab logi ja kirjutab olekufaili Isaac Simile (lõputöö alapeatükk 3.4).

Näited (käivitada kaustast bomsh/):
  ESP-NOW koos USB-võrdluskanaliga:
    python -m bridge.main --radio-port COM5 --usb-port COM3
  UDP / TCP / MQTT:
    python -m bridge.main --udp-port 5005 --usb-port COM3
    python -m bridge.main --tcp-port 5006 --usb-port COM3
    python -m bridge.main --mqtt-broker 127.0.0.1 --mqtt-qos 1 --usb-port COM3
  Roboti juhtimine (küünarliigese nurk ja randme asend):
    python -m bridge.main --radio-port COM5 --elbow --arm-position --arm-l1 0.255 --arm-l2 0.285

Enter konsoolis kalibreerib: käsi sirge ja rippub alla. Ctrl+C lõpetab katse
ja kirjutab logi kausta logs/.
"""

from __future__ import annotations

import argparse
import json
import queue
import sys
import threading
import time
import traceback
from pathlib import Path

from bridge.processing import to_row
from bridge.processing.arm_position import ArmPositionKinematics
from bridge.processing.elbow import ElbowKinematics
from bridge.processing.filters import ElbowVelocityGate, RollingMedian, WristVelocityGate
from bridge.storage.logger import RunLogger, RunMetadata, make_run_id
from bridge.transport import TimestampedPacket, bp
from bridge.transport.mqtt import MqttTransport
from bridge.transport.serial import SerialTransport
from bridge.transport.tcp import TcpTransport
from bridge.transport.udp import UdpTransport

ROOT = Path(__file__).resolve().parent.parent
LIVE_STATE_PATH = ROOT / "live_state.json"      # olekufail Isaac Simile
SIM_FEEDBACK_PATH = ROOT / "sim_feedback.json"  # Isaac Simi tagasisidefail


def _reader_thread(transport, out_q: "queue.Queue[TimestampedPacket | None]",
                   stop_flag: list[bool], reconnect: bool) -> None:
    """Igal vastuvõtumoodulil on oma lõim, mis paneb paketid ühisesse järjekorda.

    Kui --reconnect on sees ja jadaport kaob (vastuvõtja eemaldati), proovib
    lõim porti iga 0,5 s järel uuesti avada ja katse jätkub sama logiga.
    """
    while True:
        try:
            for tpkt in transport.read_packets():
                out_q.put(tpkt)
                if stop_flag[0]:
                    out_q.put(None)
                    return
            break
        except Exception as e:
            if stop_flag[0] or not reconnect:
                break
            print(f"[sild] {transport.port_name}: port kadus ({e}), proovin uuesti avada")
            transport.close()
            reopened = False
            while not stop_flag[0]:
                time.sleep(0.5)
                try:
                    transport.open()
                    transport.extractor = bp.FrameExtractor()
                    reopened = True
                    break
                except Exception:
                    continue
            if not reopened:
                break
            print(f"[sild] {transport.port_name}: ühendus taastus")
    out_q.put(None)


def _calibration_listener(elbow: ElbowKinematics | None, arm: ArmPositionKinematics | None,
                          stop_flag: list[bool], calib_seq: list[int]) -> None:
    """Enter konsoolis kalibreerib küünarliigese nurga ja randme asendi korraga.

    calib_seq suureneb iga kalibreerimisega ja kirjutatakse igale logi reale.
    """
    while not stop_flag[0]:
        try:
            input()
        except EOFError:
            return
        ok = False
        if elbow is not None and elbow.calibrate():
            ok = True
        if arm is not None and arm.calibrate_reference():
            ok = True
        if ok:
            calib_seq[0] += 1
            print(f">>> kalibreeritud (calib_seq={calib_seq[0]})")
        else:
            print(">>> kalibreerimine ebaõnnestus: mõlemalt andurilt pole veel paketti saabunud")


def _read_sim_feedback(path: Path) -> dict:
    """Isaac Simi tagasisidefail: ohutuskihi olek ja silutud sihtnurgad."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return {}


def _write_live_state(path: Path, row: dict, elbow_gate: ElbowVelocityGate | None,
                      elbow_median: RollingMedian | None, wrist_gate: WristVelocityGate | None) -> None:
    """Kirjutab olekufaili filtreeritud küünarliigese nurga ja randme asendi.

    Uus seis kirjutatakse esmalt ajutisse faili, mis seejärel asendab
    olekufaili korraga, et Isaac Sim ei loeks poolikut faili.
    """
    angle = row.get("elbow_angle_deg")
    wrist_x = row.get("wrist_x")
    if angle is None and wrist_x is None:
        return
    t_ns = row.get("t_pc_recv_ns")
    payload: dict = {"t_pc_recv_ns": t_ns}
    if angle is not None:
        if elbow_gate is not None:
            angle = elbow_gate.push(angle, t_ns)
        if elbow_median is not None:
            angle = elbow_median.push(angle)
        payload["elbow_angle_deg"] = angle
        payload["elbow_calibrated"] = bool(row.get("elbow_calibrated"))
    if wrist_x is not None:
        wrist_y, wrist_z = row.get("wrist_y"), row.get("wrist_z")
        if wrist_gate is not None:
            wrist_x, wrist_y, wrist_z = wrist_gate.push(wrist_x, wrist_y, wrist_z, t_ns)
        payload.update(wrist_x=wrist_x, wrist_y=wrist_y, wrist_z=wrist_z,
                       arm_calibrated=bool(row.get("arm_calibrated")))
    tmp_path = path.with_suffix(".json.tmp")
    try:
        tmp_path.write_text(json.dumps(payload))
        tmp_path.replace(path)
    except OSError:
        # Windowsis ei saa faili asendada, kui Isaac Sim seda samal hetkel loeb;
        # sel juhul jääb üks uuendus vahele ja järgmine pakett kirjutab uuesti.
        pass


def _parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--radio-port", help="ESP-NOW vastuvõtja jadaport")
    ap.add_argument("--usb-port", help="anduri jadaport (USB-võrdluskanal)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--udp-port", type=int, help="UDP port")
    ap.add_argument("--tcp-port", type=int, help="TCP port")
    ap.add_argument("--mqtt-broker", help="MQTT vahendusserveri aadress")
    ap.add_argument("--mqtt-port", type=int, default=1883)
    ap.add_argument("--mqtt-qos", type=int, default=0, choices=[0, 1])
    ap.add_argument("--mqtt-topic", default="bomsh/sensor")
    ap.add_argument("--channel-name", help="sidearhitektuuri nimi logis (vaikimisi paketist)")
    ap.add_argument("--distance", type=float, default=1.0, help="kaugus meetrites (logi nimes)")
    ap.add_argument("--background", default="clean", choices=["clean", "loaded"],
                    help="puhas või koormatud tingimus")
    ap.add_argument("--mode", default="LIVE", choices=["LIVE", "REPLAY_FILE"])
    ap.add_argument("--rep", type=int, default=1, help="korduse number")
    ap.add_argument("--out", help="logi kaust (vaikimisi logs/)")
    ap.add_argument("--every", type=int, default=10, help="konsooli väljund iga N-nda paketi järel")
    ap.add_argument("--elbow", action="store_true", help="arvuta küünarliigese nurk")
    ap.add_argument("--arm-position", action="store_true", help="arvuta randme asend")
    ap.add_argument("--arm-l1", type=float, help="õlavarre pikkus, m")
    ap.add_argument("--arm-l2", type=float, help="küünarvarre pikkus, m")
    ap.add_argument("--reconnect", action="store_true",
                    help="jadapordi kadumisel ava see uuesti ja jätka sama katset")
    args = ap.parse_args()
    if not any([args.radio_port, args.usb_port, args.udp_port, args.tcp_port, args.mqtt_broker]):
        ap.error("vaja on vähemalt üht vastuvõtumoodulit")
    if args.arm_position and (args.arm_l1 is None or args.arm_l2 is None):
        ap.error("--arm-position vajab --arm-l1 ja --arm-l2")
    return args


def main() -> int:
    args = _parse_args()

    # Windowsi süsteemitaimer töötab vaikimisi ~15,6 ms sammuga; 1 ms samm
    # muudab saabumisajad täpsemaks. Taastatakse katse lõpus.
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)

    out_dir = Path(args.out) if args.out else ROOT / "logs"
    use_robot = args.elbow or args.arm_position

    # Eelmise katse olekufail lähtestatakse, et robot ei saaks vanu andmeid.
    if use_robot and LIVE_STATE_PATH.exists():
        LIVE_STATE_PATH.write_text(json.dumps({
            "t_pc_recv_ns": None, "elbow_angle_deg": None, "elbow_calibrated": False,
            "wrist_x": None, "wrist_y": None, "wrist_z": None, "arm_calibrated": False,
        }))

    # USB-võrdluskanal on "usb", võrreldav sidearhitektuur on "radio".
    transports: list = []
    if args.radio_port:
        transports.append(SerialTransport(args.radio_port, baud=args.baud, source="radio"))
    if args.usb_port:
        transports.append(SerialTransport(args.usb_port, baud=args.baud, source="usb"))
    if args.udp_port:
        transports.append(UdpTransport(args.udp_port, source="radio"))
    if args.tcp_port:
        transports.append(TcpTransport(args.tcp_port, source="radio"))
    if args.mqtt_broker:
        transports.append(MqttTransport(args.mqtt_broker, args.mqtt_port, args.mqtt_topic,
                                        args.mqtt_qos, source="radio"))
    for t in transports:
        print(f"Avan {t.port_name} ({t.source})")
        t.open()

    q: "queue.Queue[TimestampedPacket | None]" = queue.Queue()
    stop_flag = [False]
    threads = [threading.Thread(target=_reader_thread, args=(t, q, stop_flag, args.reconnect), daemon=True)
               for t in transports]
    for th in threads:
        th.start()

    elbow = ElbowKinematics() if args.elbow else None
    arm_kin = ArmPositionKinematics(args.arm_l1, args.arm_l2) if args.arm_position else None
    elbow_gate = ElbowVelocityGate(max_speed_deg_s=500.0) if elbow else None
    elbow_median = RollingMedian(5) if elbow else None
    wrist_gate = WristVelocityGate(max_speed_m_s=4.0) if arm_kin else None

    calib_seq = [0]
    if use_robot:
        threading.Thread(target=_calibration_listener, args=(elbow, arm_kin, stop_flag, calib_seq),
                         daemon=True).start()
        print("Sirge käsi alla ja vajuta Enter kalibreerimiseks.")

    print(f"Kuulan ({len(transports)} allikat). Ctrl+C lõpetab.")

    logger: RunLogger | None = None
    seen = 0
    t0 = time.time()
    last_id: dict[tuple[str, int], int] = {}   # (allikas, andur) -> viimane paketi number
    dropped: dict[tuple[str, int], int] = {}
    alive = len(transports)

    try:
        while alive > 0:
            # Ooteaeg, et Ctrl+C jõuaks Windowsis kohale ka pakettide vahel.
            try:
                item = q.get(timeout=0.5)
            except queue.Empty:
                continue
            if item is None:
                alive -= 1
                continue
            tpkt = item
            pkt = tpkt.pkt

            if logger is None:
                # Logi nimi tuleb esimesest kehtivast paketist.
                try:
                    bp.Channel(pkt.channel_id)
                except ValueError:
                    continue
                run_id = make_run_id(pkt.channel_id, args.distance, args.background, args.rep)
                logger = RunLogger(RunMetadata(
                    run_id=run_id, channel_id=pkt.channel_id,
                    channel_name=args.channel_name or pkt.channel_name, mode=args.mode,
                    sensor_ids=[pkt.sensor_id], distance_m=args.distance,
                    background_load=args.background, payload_bytes=bp.PACKET_SIZE,
                ), out_dir)
                print(f"run_id = {run_id}")
            if pkt.sensor_id not in logger.meta.sensor_ids:
                logger.meta.sensor_ids.append(pkt.sensor_id)

            row = to_row(tpkt, elbow, arm_kin)
            row["calib_seq"] = calib_seq[0]
            if use_robot:
                fb = _read_sim_feedback(SIM_FEEDBACK_PATH)
                row["sim_safe_stop_active"] = fb.get("safe_stop_active")
                row["sim_elbow_deg"] = fb.get("elbow_deg")
                row["sim_shoulder_pitch_deg"] = fb.get("shoulder_pitch_deg")
                row["sim_shoulder_roll_deg"] = fb.get("shoulder_roll_deg")
            logger.add_row(row)

            if use_robot:
                _write_live_state(LIVE_STATE_PATH, row, elbow_gate, elbow_median, wrist_gate)

            # Kadunud paketid konsooli jaoks; kahanev number tähendab anduri taaskäivitust.
            key = (tpkt.source, pkt.sensor_id)
            if key in last_id and pkt.packet_id - last_id[key] > 1:
                dropped[key] = dropped.get(key, 0) + pkt.packet_id - last_id[key] - 1
            last_id[key] = pkt.packet_id

            seen += 1
            if seen % args.every == 0:
                rate = seen / max(time.time() - t0, 1e-9)
                extra = ""
                if row.get("elbow_angle_deg") is not None:
                    extra += f"  nurk={row['elbow_angle_deg']:+6.1f}"
                if row.get("wrist_x") is not None:
                    extra += f"  ranne=({row['wrist_x']:+.2f},{row['wrist_y']:+.2f},{row['wrist_z']:+.2f})"
                print(f"#{pkt.packet_id:>8} {tpkt.source:<5} andur={pkt.sensor_id} {pkt.channel_name:<14} "
                      f"{rate:5.1f} Hz  kadunud={sum(dropped.values())}  ridu={len(logger)}{extra}")
    except KeyboardInterrupt:
        pass
    finally:
        stop_flag[0] = True
        for t in transports:
            t.close()
        for th in threads:
            th.join(timeout=1.0)
        if sys.platform == "win32":
            import ctypes
            ctypes.windll.winmm.timeEndPeriod(1)

        print(f"\nKokku {time.time() - t0:.1f} s, pakette {seen}")
        for t in transports:
            print(f"  {t.port_name} ({t.source}): {t.stats}")

        if logger is not None and len(logger) > 0:
            try:
                parquet_path, json_path = logger.close()
                print(f"Salvestatud: {parquet_path}\n             {json_path}")
            except Exception as e:
                print(f"Parquet-faili kirjutamine ebaõnnestus: {e}", file=sys.stderr)
                traceback.print_exc()
                csv_path = out_dir / f"{logger.meta.run_id}_FALLBACK.csv"
                logger.rows_to_csv_fallback(csv_path)
                print(f"Andmed salvestati CSV-faili: {csv_path}")
        else:
            print("Ühtegi rida ei salvestatud.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
