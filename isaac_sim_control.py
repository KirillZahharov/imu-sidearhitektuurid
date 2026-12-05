"""
Isaac Simi juhtimisskript (lõputöö alapeatükid 3.5 ja 3.6).

Käivitatakse Isaac Simi Script Editoris, kui stseenis on Unitree G1 mudel
(/World/g1) ja simulatsioon töötab (Play). Igal füüsikasammul:
  1. hoitakse robotit pahkluude abil tasakaalus;
  2. ohutuskiht kontrollib, kas olekufail on uuenenud (andmevoo valvur);
  3. uue oleku korral arvutatakse paremale käele sihtnurgad ja silutakse need;
  4. sihtnurgad seatakse robotile;
  5. logifaili salvestatakse siht- ja tegelik nurk, tagasisidefaili ohutuskihi olek.
"""

import builtins
import ctypes
import json
import math
import time
from pathlib import Path

import numpy as np
import omni.physx
from isaacsim.core.prims import Articulation

# Silla kaust (live_state.json, sim_feedback.json, safety_events.jsonl, logs_f1/).
BOMSH_DIR = Path(r"C:\Users\multi\OneDrive - Tallinna Tehnikaülikool\7 Semester 2026\Lõputöö\bomsh")
LIVE_STATE_PATH = BOMSH_DIR / "live_state.json"         # sild -> Isaac Sim
SIM_FEEDBACK_PATH = BOMSH_DIR / "sim_feedback.json"     # Isaac Sim -> sild
SAFETY_EVENTS_PATH = BOMSH_DIR / "safety_events.jsonl"  # ohutuspeatusse sisenemised ja väljumised
TRACE_PATH = BOMSH_DIR / "logs_f1" / f"sim_trace_{time.strftime('%Y%m%d_%H%M%S')}.csv"

robot = Articulation(prim_paths_expr="/World/g1")
robot.initialize()

JOINT_NAMES = list(robot.dof_names)


def _idx(name: str) -> int:
    return JOINT_NAMES.index(name)


# Seisuasend: kõik liigesed 0, parem käsi alla rippumas.
target_q = np.zeros(len(JOINT_NAMES), dtype=float)

_ankle_idx = {
    "left_pitch": _idx("left_ankle_pitch_joint"), "left_roll": _idx("left_ankle_roll_joint"),
    "right_pitch": _idx("right_ankle_pitch_joint"), "right_roll": _idx("right_ankle_roll_joint"),
}
_elbow_idx = _idx("right_elbow_joint")
_shoulder_pitch_idx = _idx("right_shoulder_pitch_joint")
_shoulder_roll_idx = _idx("right_shoulder_roll_joint")

# Parema käe algasend enne kalibreeritud andmete saabumist.
target_q[_elbow_idx] = math.radians(90.0)
target_q[_shoulder_pitch_idx] = math.radians(-5.4)
target_q[_shoulder_roll_idx] = math.radians(-3.7)

# ---------------------------------------------------------------------------
#  Tasakaal: pahkluude parandus kere kalde järgi (P-regulaator)
# ---------------------------------------------------------------------------

KP_ROLL = 0.35
KP_PITCH = 0.35
MAX_CORR = math.radians(8.0)


def _roll_pitch_deg(w, x, y, z):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return math.degrees(roll), math.degrees(pitch)


def apply_balance():
    _positions, orientations = robot.get_world_poses()
    roll_deg, pitch_deg = _roll_pitch_deg(*orientations[0])
    corr_roll = max(-MAX_CORR, min(MAX_CORR, math.radians(-KP_ROLL * roll_deg)))
    corr_pitch = max(-MAX_CORR, min(MAX_CORR, math.radians(-KP_PITCH * pitch_deg)))
    target_q[_ankle_idx["left_roll"]] = corr_roll
    target_q[_ankle_idx["right_roll"]] = corr_roll
    target_q[_ankle_idx["left_pitch"]] = corr_pitch
    target_q[_ankle_idx["right_pitch"]] = corr_pitch


# ---------------------------------------------------------------------------
#  Käe sihtnurgad
# ---------------------------------------------------------------------------

# Küünarliiges: mudelis vastab sirge käsi 90 kraadile, piirang 0-150 kraadi.
ELBOW_STRAIGHT_OFFSET_DEG = 90.0
ELBOW_SIGN = -1.0
ELBOW_CLAMP_MIN_DEG = 0.0
ELBOW_CLAMP_MAX_DEG = 150.0

# Õlaliigese kaks nurka randme asendist: pitch randme kõrgusest (z),
# roll randme külgasendist (y). Kordajad valiti katseliselt.
PITCH_BASE_DEG = -65.0
PITCH_GAIN_DEG_PER_M = 150.0
PITCH_SIGN = -1.0
PITCH_CLAMP_MIN_DEG = -150.0
PITCH_CLAMP_MAX_DEG = 60.0

ROLL_BASE_DEG = -16.0
ROLL_GAIN_DEG_PER_M = 180.0
ROLL_SIGN = 1.0
ROLL_CLAMP_MIN_DEG = -55.0
ROLL_CLAMP_MAX_DEG = 35.0

# Anduritel puudub magnetomeeter, seega horisontaaltelgede suund sõltub
# kalibreerimisest; randme asendit pööratakse vertikaaltelje ümber.
YAW_OFFSET_DEG = -60.5
Y_DEADZONE_M = 0.05

# Eksponentsiaalne silumine: igal uuendusel liigub silutud nurk 15 % uue väärtuse suunas.
SMOOTHING_ALPHA = 0.15


def _rotate_xy(x, y, offset_deg):
    phi = math.radians(offset_deg)
    return x * math.cos(phi) + y * math.sin(phi), -x * math.sin(phi) + y * math.cos(phi)


def _apply_deadzone(value, deadzone):
    if abs(value) <= deadzone:
        return 0.0
    return value - math.copysign(deadzone, value)


_smooth_elbow_deg = None
_smooth_pitch_deg = None
_smooth_roll_deg = None
_last_live_mtime = None

# ---------------------------------------------------------------------------
#  Ohutuskiht: andmevoo valvur
# ---------------------------------------------------------------------------

WATCHDOG_TIMEOUT_S = 0.5  # nii kaua ilma uue olekuta -> ohutuspeatus

_safe_stop_active = False
_last_update_wall_ns = None
_safe_stop_since_ns = None
_pending_safety_events: list = []


def _flush_safety_events() -> None:
    """Kirjutab ootel sündmused faili. Kui fail on hetkel lukus (OneDrive),
    jääb sündmus järjekorda ja kirjutatakse järgmisel füüsikasammul.
    Sündmuse aeg on märgitud selle tekkimise hetkel."""
    while _pending_safety_events:
        t_wall_ns, event = _pending_safety_events[0]
        try:
            with open(SAFETY_EVENTS_PATH, "a", encoding="utf-8") as f:
                f.write(json.dumps({"t_wall_ns": t_wall_ns, "event": event}) + "\n")
        except OSError:
            return
        _pending_safety_events.pop(0)


def _append_safety_event(event: str) -> None:
    _pending_safety_events.append((time.time_ns(), event))
    _flush_safety_events()


def check_watchdog() -> None:
    """Kui olekufail pole uuenenud kauem kui WATCHDOG_TIMEOUT_S, ohutuspeatus:
    uusi sihtnurki ei seata ja käsi jääb viimasesse asendisse."""
    global _safe_stop_active, _safe_stop_since_ns
    if _last_update_wall_ns is None or _safe_stop_active:
        return
    if (time.time_ns() - _last_update_wall_ns) / 1e9 > WATCHDOG_TIMEOUT_S:
        _safe_stop_active = True
        _safe_stop_since_ns = time.time_ns()
        print("[ohutus] andmed puuduvad, ohutuspeatus")
        _append_safety_event("safe_stop_enter")


def _write_sim_feedback() -> None:
    """Tagasisidefail sillale: ohutuskihi olek ja silutud sihtnurgad."""
    payload = {
        "t_wall_ns": time.time_ns(),
        "elbow_deg": _smooth_elbow_deg,
        "shoulder_pitch_deg": _smooth_pitch_deg,
        "shoulder_roll_deg": _smooth_roll_deg,
        "safe_stop_active": _safe_stop_active,
        "safe_stop_since_ns": _safe_stop_since_ns,
    }
    tmp_path = SIM_FEEDBACK_PATH.with_suffix(".json.tmp")
    try:
        tmp_path.write_text(json.dumps(payload))
        tmp_path.replace(SIM_FEEDBACK_PATH)
    except OSError:
        pass  # järgmine füüsikasamm kirjutab uuesti


# ---------------------------------------------------------------------------
#  Olekufaili lugemine ja käe juhtimine
# ---------------------------------------------------------------------------

# Logi väljad viimasest rakendatud olekust.
_trace_fresh = False
_trace_recv_ns = ""
_trace_apply_ns = ""
_trace_raw_elbow = ""


def apply_arm_from_bridge():
    global _last_live_mtime, _smooth_elbow_deg, _smooth_pitch_deg, _smooth_roll_deg
    global _last_update_wall_ns, _safe_stop_active, _safe_stop_since_ns
    global _trace_fresh, _trace_recv_ns, _trace_apply_ns, _trace_raw_elbow

    # Fail loetakse ainult siis, kui selle muutmisaeg on muutunud.
    try:
        st = LIVE_STATE_PATH.stat()
    except OSError:
        return
    if _last_live_mtime is not None and st.st_mtime == _last_live_mtime:
        return
    first_read = _last_live_mtime is None
    _last_live_mtime = st.st_mtime
    # Eelmisest katsest jäänud vana faili ei rakendata.
    if first_read and (time.time() - st.st_mtime) > WATCHDOG_TIMEOUT_S:
        return

    # Fail uuenes: andmed tulevad, vajaduse korral väljutakse ohutuspeatusest.
    _last_update_wall_ns = time.time_ns()
    if _safe_stop_active:
        _safe_stop_active = False
        _safe_stop_since_ns = None
        print("[ohutus] andmed tulevad taas, ohutuspeatus lõpeb")
        _append_safety_event("safe_stop_exit")

    try:
        with open(LIVE_STATE_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, json.JSONDecodeError):
        return
    if not data.get("elbow_calibrated") or not data.get("arm_calibrated"):
        return
    elbow_deg = data.get("elbow_angle_deg")
    wrist_x, wrist_y, wrist_z = data.get("wrist_x"), data.get("wrist_y"), data.get("wrist_z")
    if None in (elbow_deg, wrist_x, wrist_y, wrist_z):
        return

    raw_elbow = ELBOW_SIGN * elbow_deg + ELBOW_STRAIGHT_OFFSET_DEG
    raw_pitch = PITCH_BASE_DEG + PITCH_SIGN * PITCH_GAIN_DEG_PER_M * wrist_z
    _x_rot, y_rot = _rotate_xy(wrist_x, wrist_y, YAW_OFFSET_DEG)
    raw_roll = ROLL_BASE_DEG + ROLL_SIGN * ROLL_GAIN_DEG_PER_M * _apply_deadzone(y_rot, Y_DEADZONE_M)
    raw_pitch = max(PITCH_CLAMP_MIN_DEG, min(PITCH_CLAMP_MAX_DEG, raw_pitch))
    raw_roll = max(ROLL_CLAMP_MIN_DEG, min(ROLL_CLAMP_MAX_DEG, raw_roll))

    if _smooth_elbow_deg is None:
        _smooth_elbow_deg, _smooth_pitch_deg, _smooth_roll_deg = raw_elbow, raw_pitch, raw_roll
    else:
        _smooth_elbow_deg += SMOOTHING_ALPHA * (raw_elbow - _smooth_elbow_deg)
        _smooth_pitch_deg += SMOOTHING_ALPHA * (raw_pitch - _smooth_pitch_deg)
        _smooth_roll_deg += SMOOTHING_ALPHA * (raw_roll - _smooth_roll_deg)
    _smooth_elbow_deg = max(ELBOW_CLAMP_MIN_DEG, min(ELBOW_CLAMP_MAX_DEG, _smooth_elbow_deg))

    target_q[_elbow_idx] = math.radians(_smooth_elbow_deg)
    target_q[_shoulder_pitch_idx] = math.radians(_smooth_pitch_deg)
    target_q[_shoulder_roll_idx] = math.radians(_smooth_roll_deg)

    _trace_fresh = True
    _trace_apply_ns = time.time_ns()
    _trace_raw_elbow = f"{raw_elbow:.4f}"
    recv = data.get("t_pc_recv_ns")
    _trace_recv_ns = recv if recv is not None else ""


# ---------------------------------------------------------------------------
#  Logi: igal füüsikasammul siht- ja tegelik nurk (viivituse jaotuse mõõtmiseks)
# ---------------------------------------------------------------------------
#  recv_ns  - paketi saabumisaeg sillas (olekufailist)
#  apply_ns - aeg, mil Isaac Sim selle oleku rakendas
#  fresh=1  - sellel sammul rakendati uus olek

# Windowsi taimeri samm 1 ms, et time.time_ns() oleks piisavalt täpne.
try:
    ctypes.windll.winmm.timeBeginPeriod(1)
except Exception:
    pass

_TRACE_HEADER = ("t_wall_ns,dt_s,fresh,recv_ns,apply_ns,"
                 "elbow_tgt_deg,elbow_meas_deg,pitch_tgt_deg,pitch_meas_deg,"
                 "roll_tgt_deg,roll_meas_deg,safe_stop,elbow_raw_deg\n")
_trace_buf: list = []
_trace_last_flush = time.monotonic()


def _trace_flush() -> None:
    """Kirjutab puhvri faili kord sekundis; ebaõnnestumisel jäävad read puhvrisse."""
    global _trace_buf
    if not _trace_buf:
        return
    try:
        TRACE_PATH.parent.mkdir(parents=True, exist_ok=True)
        need_header = not TRACE_PATH.exists() or TRACE_PATH.stat().st_size == 0
        with open(TRACE_PATH, "a", encoding="utf-8", newline="") as f:
            if need_header:
                f.write(_TRACE_HEADER)
            f.write("".join(_trace_buf))
    except OSError:
        return
    _trace_buf = []


def _trace_step(dt) -> None:
    global _trace_fresh, _trace_last_flush
    q = robot.get_joint_positions()
    if hasattr(q, "detach"):  # GPU-režiimis torch-tensor
        q = q.detach().cpu().numpy()
    q = np.asarray(q, dtype=float).reshape(-1)
    k = 180.0 / math.pi
    _trace_buf.append(
        f"{time.time_ns()},{float(dt):.6f},{1 if _trace_fresh else 0},"
        f"{_trace_recv_ns},{_trace_apply_ns},"
        f"{target_q[_elbow_idx] * k:.4f},{q[_elbow_idx] * k:.4f},"
        f"{target_q[_shoulder_pitch_idx] * k:.4f},{q[_shoulder_pitch_idx] * k:.4f},"
        f"{target_q[_shoulder_roll_idx] * k:.4f},{q[_shoulder_roll_idx] * k:.4f},"
        f"{1 if _safe_stop_active else 0},{_trace_raw_elbow}\n")
    _trace_fresh = False
    if time.monotonic() - _trace_last_flush >= 1.0:
        _trace_last_flush = time.monotonic()
        _trace_flush()


# ---------------------------------------------------------------------------
#  Füüsikasammu funktsioon
# ---------------------------------------------------------------------------

STEP_ERR_LIMIT = 20
_step_err_streak = 0


def on_physics_step(dt):
    global _step_err_streak
    try:
        apply_balance()
        check_watchdog()
        apply_arm_from_bridge()
        robot.set_joint_position_targets(target_q.reshape(1, -1))
        _trace_step(dt)
        _write_sim_feedback()
        _flush_safety_events()
        _step_err_streak = 0
    except Exception as e:
        # Nt pärast Stop/Play ei ole robot enam kehtiv; korduvate vigade korral
        # lõpetatakse tellimus.
        _step_err_streak += 1
        if _step_err_streak == 1:
            print(f"[viga] on_physics_step: {e!r}")
        if _step_err_streak >= STEP_ERR_LIMIT:
            builtins._bomsh_physics_sub.unsubscribe()
            print("[viga] tellimus lõpetatud; vajuta Play ja käivita skript uuesti")


# Script Editor jätab eelmise käivituse tellimuse alles; see tühistatakse,
# et füüsikasammu funktsioon ei töötaks mitu korda.
try:
    builtins._bomsh_physics_sub.unsubscribe()
except AttributeError:
    pass

builtins._bomsh_physics_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(on_physics_step)
print(f"Valmis. Ootan silla andmeid ({LIVE_STATE_PATH.name}), logi: {TRACE_PATH.name}")
