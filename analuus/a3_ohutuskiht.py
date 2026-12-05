# -*- coding: utf-8 -*-
"""Käitumine side halvenemisel ja katkemisel (alapeatükk 5.3):
tabelid 5.4 ja 5.5 ning lisa 3 tabel L3.3 ja lisa 5 tabel L5.1.

1. Tugevam taustakoormus (umbes 40 Mbit/s, andmed/tugev_koormus): lisaviivitus, saatmissagedus ja andmete vanus.
   Saatmissagedus = USB-koopiate arv sekundis, s.t mitu paketti andur tegelikult saatis.
2. Side katkemine (andmed/katkestused, sama arvuti kell):
     peatumisaeg = ohutuspeatusse sisenemine - viimane pakett enne katkestust;
     jätkamisaeg = ohutuspeatusest väljumine - esimene pakett pärast katkestust.
   Arvesse lähevad ainult vähemalt 0,5 s pikkused katkestused andmevoos. Ohutuspeatuse sündmused,
   millele andmevoos katkestust ei vasta, jäetakse välja.
Väljund: valjund/a3_ohutuskiht.xlsx
"""
import json

import numpy as np
import pandas as pd

from yhine import ANDMED, KANAL, andmete_vanus, jarjesta, nimest, paarid, salvesta

LAVI_S = 0.5
# Side katkemise katsed, mis on töös kasutatud (kõik 17.11.2026)
KATKESTUSE_KATSED = [
    "2026-11-17T14-40-11_ch1_d1m_clean_r01.parquet",
    "2026-11-17T14-48-19_ch1_d1m_clean_r02.parquet",
    "2026-11-17T15-33-22_ch2_d1m_clean_r01.parquet",
    "2026-11-17T18-33-49_ch5_d1m_clean_r01.parquet",
    "2026-11-17T18-41-41_ch5_d1m_clean_r01.parquet",
    "2026-11-17T18-54-03_ch3_d1m_clean_r01.parquet",
    "2026-11-17T19-21-24_ch4_d1m_clean_r01.parquet",
]

# ---------------------------------------------------------------- 1. tugevam taustakoormus
read = []
for f in sorted((ANDMED / "tugev_koormus").glob("*.parquet")):
    ch, _, kordus = nimest(f)
    p = paarid(f)
    d = p["delta_ms"]
    kestus_s = (p["t_usb_ns"].max() - p["t_usb_ns"].min()) / 1e9
    v = andmete_vanus(f)
    read.append({"Sidearhitektuur": KANAL[ch], "Kordus": kordus, "Saatmissagedus, Hz": len(d) / kestus_s,
                 "Lisaviivituse mediaan, ms": d.median(), "Lisaviivituse P99, ms": d.quantile(0.99),
                 "Suurim lisaviivitus, ms": d.max(), "Suurim andmete vanus, ms": v["suurim"]})
L33 = jarjesta(pd.DataFrame(read), tingimus=False)
T54 = (L33.groupby("Sidearhitektuur", sort=False)
          .agg(**{"Mediaan, ms": ("Lisaviivituse mediaan, ms", "median"),
                  "P99, ms": ("Lisaviivituse P99, ms", "mean"),
                  "Suurim lisaviivitus, ms": ("Suurim lisaviivitus, ms", "max"),
                  "Suurim andmete vanus, ms": ("Suurim andmete vanus, ms", "max"),
                  "Saatmissagedus, Hz": ("Saatmissagedus, Hz", "mean")}).reset_index())
print("Tabel 5.4\n", T54.round(1).to_string(index=False))

# ---------------------------------------------------------------- 2. side katkemine
with open(ANDMED / "katkestused" / "safety_events.jsonl", encoding="utf-8") as fh:
    S = pd.DataFrame([json.loads(r) for r in fh if r.strip()])

read, valed = [], 0
for nimi in KATKESTUSE_KATSED:
    ch, _, _ = nimest(nimi)
    df = pd.read_parquet(ANDMED / "katkestused" / nimi)
    t = df[df["source"] == "radio"].sort_values("t_pc_recv_ns")["t_pc_recv_ns"].to_numpy(dtype=np.int64)
    s = S[(S["t_wall_ns"] >= t[0]) & (S["t_wall_ns"] <= t[-1] + 5_000_000_000)]
    sisse = s[s["event"] == "safe_stop_enter"]["t_wall_ns"].to_numpy()
    valja = s[s["event"] == "safe_stop_exit"]["t_wall_ns"].to_numpy()
    kasutatud = set()
    for i in np.where(np.diff(t) >= LAVI_S * 1e9)[0]:
        viimane, esimene = t[i], t[i + 1]
        en = [x for x in sisse if viimane < x <= esimene + 200_000_000 and x not in kasutatud]
        ex = [x for x in valja if esimene <= x <= esimene + 1_000_000_000 and x not in kasutatud]
        if not en or not ex:
            continue
        kasutatud.update([en[0], ex[0]])
        kestus = (esimene - viimane) / 1e9
        read.append({"Sidearhitektuur": KANAL[ch], "Katse algus": nimi[11:19].replace("-", ":"),
                     "Katkestuse kestus, s": kestus, "Peatumisaeg, s": (en[0] - viimane) / 1e9,
                     "Jätkamisaeg, ms": (ex[0] - esimene) / 1e6,
                     "Märkus": "iseeneslik" if kestus < 5 else ""})
    valed += len([x for x in list(sisse) + list(valja) if x not in kasutatud])
L51 = jarjesta(pd.DataFrame(read), tingimus=False)
T55 = (L51.groupby("Sidearhitektuur", sort=False)
          .agg(**{"Katkestusi": ("Peatumisaeg, s", "count"),
                  "Peatumisaeg min, s": ("Peatumisaeg, s", "min"), "Peatumisaeg max, s": ("Peatumisaeg, s", "max"),
                  "Jätkamisaeg min, ms": ("Jätkamisaeg, ms", "min"),
                  "Jätkamisaeg max, ms": ("Jätkamisaeg, ms", "max")}).reset_index())
print("\nTabel 5.5\n", T55.round(3).to_string(index=False))
print(f"\nKatkestusi kokku: {len(L51)}; välja jäetud sündmusi, millele katkestust ei vastanud: {valed}")
salvesta({"tabel_5_4": T54.round(1), "tabel_5_5": T55.round(3), "L3_3": L33.round(2), "L5_1": L51.round(3)},
         "a3_ohutuskiht")
