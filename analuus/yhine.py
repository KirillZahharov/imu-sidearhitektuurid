# -*- coding: utf-8 -*-
"""Ühised funktsioonid: andmete asukoht, logifailide lugemine, paketipaarid ja andmete vanus.

Skriptid ainult loevad logifaile ega muuda neid.
Andmekausta asukoha saab anda keskkonnamuutujaga BOMSH_ANDMED, vaikimisi on see
analuus-kaustast üks tase kõrgemal.
"""
from __future__ import annotations

import os
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

ANDMED = Path(os.environ.get("BOMSH_ANDMED", Path(__file__).resolve().parents[1]))
VALJUND = Path(__file__).resolve().parent / "valjund"

# Failinimi: <aeg>_ch<kanal>_d1m_<clean|loaded>_r<kordus>.parquet
NIMI_RE = re.compile(r"_ch(\d)_d1m_(clean|loaded)_r(\d+)\.parquet$")
KANAL = {1: "ESP-NOW", 2: "UDP", 3: "TCP", 4: "MQTT QoS 0", 5: "MQTT QoS 1"}
TINGIMUS = {"clean": "puhas", "loaded": "koormatud"}
JARJEKORD = list(KANAL.values())


def nimest(path: Path) -> tuple[int, str, int]:
    """Failinimest: (kanali number, 'clean' või 'loaded', korduse number)."""
    m = NIMI_RE.search(Path(path).name)
    if not m:
        raise ValueError(f"Failinimi ei vasta katse nimele: {Path(path).name}")
    return int(m[1]), m[2], int(m[3])


def side_tasandi_failid() -> list[Path]:
    """Side tasandi seeria 50 katset: puhas tingimus kaustas 'logs/valid test 1 delta',
    koormatud tingimus kaustas 'logs'."""
    puhas = sorted((ANDMED / "logs" / "valid test 1 delta").glob("*_d1m_clean_r*.parquet"))
    koormatud = sorted((ANDMED / "logs").glob("*_d1m_loaded_r*.parquet"))
    return puhas + koormatud


def leia(kanal: int, tingimus: str, kordus: int) -> Path:
    """Side tasandi seeria ühe katse fail."""
    for f in side_tasandi_failid():
        if nimest(f) == (kanal, tingimus, kordus):
            return f
    raise FileNotFoundError(f"katset ch{kanal} {tingimus} r{kordus} ei leitud")


def paarid(path: Path) -> pd.DataFrame:
    """Sama paketi raadio- ja USB-koopia ühes reas ning lisaviivitus (valem 4.1).

    Arvesse võetakse ainult korrektse kontrollsummaga taasesituse paketid. Kui sama pakett
    saabus mitu korda, kasutatakse esimest koopiat.
    """
    df = pd.read_parquet(path)
    df = df[(df["crc_ok"] == True) & (df["is_replay"] == True)]  # noqa: E712
    raadio = df[df["source"] == "radio"][["packet_id", "t_pc_recv_ns"]]
    usb = df[df["source"] == "usb"][["packet_id", "t_pc_recv_ns"]]
    raadio = raadio.sort_values("t_pc_recv_ns").drop_duplicates("packet_id")
    usb = usb.sort_values("t_pc_recv_ns").drop_duplicates("packet_id")
    p = raadio.rename(columns={"t_pc_recv_ns": "t_radio_ns"}).merge(
        usb.rename(columns={"t_pc_recv_ns": "t_usb_ns"}), on="packet_id", how="inner")
    p["delta_ms"] = (p["t_radio_ns"] - p["t_usb_ns"]) / 1e6
    return p.sort_values("packet_id").reset_index(drop=True)


def andmete_vanus(path: Path) -> dict:
    """Andmete vanus silla sisendis [Kaul jt 2012].

    Iga uuema paketi saabumisel langeb vanus selle paketi lisaviivituseni ja kasvab seejärel
    ühtlaselt kuni järgmise uuema paketini (saehammas). Paketi tekkeajaks loetakse selle
    USB-koopia saabumisaeg. Keskmine = saehamba pindala / kestus, P99 arvutatakse 0,5 ms
    sammuga ajateljel, suurim = suurim tipp.
    """
    p = paarid(path).sort_values("t_radio_ns").reset_index(drop=True)
    pid = p["packet_id"].to_numpy()
    uuem = np.r_[True, pid[1:] > np.maximum.accumulate(pid)[:-1]]   # vanemad paketid ei uuenda andmeid
    p = p[uuem]
    T = p["t_radio_ns"].to_numpy(dtype=np.int64) / 1e6
    G = p["t_usb_ns"].to_numpy(dtype=np.int64) / 1e6
    kestus = T[1:] - T[:-1]
    algus = T[:-1] - G[:-1]                       # vanus vahetult pärast paketi saabumist
    tipp = T[1:] - G[:-1]                         # vanus vahetult enne järgmist paketti
    keskmine = ((algus + tipp) / 2 * kestus).sum() / kestus.sum()
    n = np.maximum(1, np.round(kestus / 0.5).astype(int))
    nihe = np.concatenate([np.arange(k) * (d / k) for k, d in zip(n, kestus)])
    vanused = np.repeat(algus, n) + nihe
    return {"keskmine": keskmine, "p99": float(np.percentile(vanused, 99)), "suurim": tipp.max()}


def jarjesta(df: pd.DataFrame, tingimus: bool = True) -> pd.DataFrame:
    """Read sidearhitektuuride järjekorras (ESP-NOW ... MQTT QoS 1), puhas enne koormatut."""
    df = df.copy()
    df["_a"] = df["Sidearhitektuur"].map({k: i for i, k in enumerate(JARJEKORD)})
    vott = ["_a"]
    if tingimus:
        df["_t"] = df["Tingimus"].map({"puhas": 0, "koormatud": 1})
        vott.append("_t")
    if "Kordus" in df:
        vott.append("Kordus")
    return df.sort_values(vott, kind="stable").drop(columns=[c for c in ("_a", "_t") if c in df]).reset_index(drop=True)


def salvesta(tabelid: dict[str, pd.DataFrame], nimi: str) -> Path:
    """Tabelid faili valjund/<nimi>.xlsx, iga tabel eraldi lehel."""
    VALJUND.mkdir(parents=True, exist_ok=True)
    out = VALJUND / f"{nimi}.xlsx"
    with pd.ExcelWriter(out) as w:
        for leht, df in tabelid.items():
            df.to_excel(w, sheet_name=leht[:31], index=False)
    print(f"Salvestatud: {out}")
    return out
