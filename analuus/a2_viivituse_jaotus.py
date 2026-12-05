# -*- coding: utf-8 -*-
"""Viivituse jaotus anduri liigutusest roboti küünarliigeseni (alapeatükk 5.2):
tabel 5.3, Kruskal-Wallise test ning lisa 4 tabelid L4.1 ja L4.2.

Viis osa, ms:
  anduri töötlus       - näidu võtmisest paketi saatmiseni (anduri kell, paketi ajatemplid);
  side                 - lisaviivituse mediaan side tasandi seeriast (sama sidearhitektuur ja tingimus);
  töötlus arvutis      - paketi saabumisest sillas kuni rakendamiseni Isaac Simis;
  silumine             - nihe silla silumata nurgast Isaac Simi sihtnurgani miinus töötlus arvutis;
  liigese reageerimine - nihe sihtnurgast liigese tegeliku nurgani.
Nihe leitakse ristkorrelatsiooniga (Pearsoni korrelatsioon 2 ms sammuga, täpsustus paraboolilt).
Andmed: viivituse_jaotus/sild/*.parquet (sild) ja viivituse_jaotus/isaac_sim/sim_trace_*.csv.gz (Isaac Sim, iga füüsikasamm).
Väljund: valjund/a2_viivituse_jaotus.xlsx
"""
import numpy as np
import pandas as pd
from scipy.stats import kruskal

from yhine import ANDMED, KANAL, TINGIMUS, jarjesta, leia, nimest, paarid, salvesta

KATSED = ANDMED / "viivituse_jaotus" / "sild"
JALJED = sorted((ANDMED / "viivituse_jaotus" / "isaac_sim").glob("sim_trace_*.csv.gz"))  # Isaac Simi logifailid (pakitud); katse leitakse aja järgi
SAMM_S = 0.002       # ristkorrelatsiooni ajasamm
MAX_NIHE_S = 1.0     # suurim otsitav nihe


def nihe(ta, a, tb, b):
    """Kui palju jääb signaal b ajas maha signaalist a, s. Tagastab (nihe, |r|)."""
    lo, hi = max(ta[0], tb[0]), min(ta[-1], tb[-1])
    t = np.arange(lo, hi, SAMM_S)
    x, y = np.interp(t, ta, a), np.interp(t, tb, b)
    n = len(t)
    kmax = min(int(MAX_NIHE_S / SAMM_S), n // 3)
    r = np.full(kmax + 1, np.nan)
    for k in range(kmax + 1):
        xs, ys = x[: n - k] - x[: n - k].mean(), y[k:] - y[k:].mean()
        r[k] = (xs @ ys) / np.sqrt((xs @ xs) * (ys @ ys))
    k = int(np.nanargmax(np.abs(r)))
    y0, y1, y2 = abs(r[k - 1]), abs(r[k]), abs(r[k + 1])
    tapsustus = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2)       # parabooli tipp kolme punkti kaudu
    return (k + tapsustus) * SAMM_S, abs(r[k])


def side_osa():
    """Side osa side tasandi seeriast: korduste mediaanide mediaan ja P99 keskmine (tabel 5.1)."""
    out = {}
    for ch in KANAL:
        for ting in ("clean", "loaded"):
            d = [paarid(leia(ch, ting, k))["delta_ms"] for k in range(1, 6)]
            out[(ch, ting)] = (float(np.median([x.median() for x in d])),
                               float(np.mean([x.quantile(0.99) for x in d])))
    return out


def jaotus(pq, jalg, side):
    ch, ting, kordus = nimest(pq)
    df = pd.read_parquet(pq)
    df = df[(df["crc_ok"] == True) & (df["is_replay"] == True)]  # noqa: E712
    t0, t1 = int(df["t_pc_recv_ns"].min()), int(df["t_pc_recv_ns"].max())
    tr = jalg[(jalg["t_wall_ns"] >= t0) & (jalg["t_wall_ns"] <= t1 + 2_000_000_000)]
    # Analüüs algab 2 s pärast esimese paketi rakendamist robotil
    algus = int(tr.loc[tr["fresh"] == 1, "apply_ns"].iloc[0]) + 2_000_000_000
    df = df[df["t_pc_recv_ns"] >= algus]
    tr = tr[tr["t_wall_ns"] >= algus]
    aken_s = (t1 - algus) / 1e9
    hz = (df.groupby("sensor_id").size() / aken_s).min()
    tava = tr[tr["safe_stop"] == 0]
    uus = tava[(tava["fresh"] == 1) & tava["recv_ns"].between(algus, t1)]

    andur = df["device_processing_us"].median() / 1000
    side_med, side_p99 = side[(ch, ting)]
    arvuti = (uus["apply_ns"] - uus["recv_ns"]) / 1e6
    arvuti = float(arvuti[(arvuti >= 0) & (arvuti < 2000)].median())

    toores = df.dropna(subset=["elbow_angle_deg"]).sort_values("t_pc_recv_ns").drop_duplicates("t_pc_recv_ns")
    ta = (toores["t_pc_recv_ns"].to_numpy() - algus) / 1e9
    a = toores["elbow_angle_deg"].to_numpy(float)
    tt = (tava["t_wall_ns"].to_numpy() - algus) / 1e9
    siht = tava["elbow_tgt_deg"].to_numpy(float)
    tegelik = tava["elbow_meas_deg"].to_numpy(float)
    augud = np.where(np.diff(tt) > 0.5)[0]            # ohutuspeatuse korral võetakse pikim lõik
    if len(augud):
        e = np.r_[0, augud + 1, len(tt)]
        i = int(np.argmax(np.diff(e)))
        tt, siht, tegelik = tt[e[i]:e[i + 1]], siht[e[i]:e[i + 1]], tegelik[e[i]:e[i + 1]]

    n1, r1 = nihe(ta, a, tt, siht)
    n2, r2 = nihe(tt, siht, tt, tegelik)
    rtf = tr["dt_s"].iloc[1:].sum() / ((tr["t_wall_ns"].iloc[-1] - tr["t_wall_ns"].iloc[0]) / 1e9)
    piiril = float(((tava["elbow_tgt_deg"] <= 0.5) | (tava["elbow_tgt_deg"] >= 149.5)).mean())
    kehtiv = aken_s >= 60 and hz >= 40 and piiril <= 0.05 and len(uus) >= 1500 and r1 >= 0.85 and r2 >= 0.85
    return {"Sidearhitektuur": KANAL[ch], "Tingimus": TINGIMUS[ting], "Kordus": kordus, "Kehtiv": kehtiv,
            "Analüüsiaken, s": aken_s, "Väikseim anduri sagedus, Hz": hz,
            "Liiges piirangu juures, %": 100 * piiril, "Väikseim korrelatsioon": min(r1, r2),
            "Simulatsiooni kiirus reaalajast": rtf,
            "Anduri töötlus, ms": andur, "Side (mediaan), ms": side_med, "Side P99, ms": side_p99,
            "Töötlus arvutis, ms": arvuti, "Silumine, ms": n1 * 1000 - arvuti,
            "Liigese reageerimine, ms": n2 * 1000}


jalg = pd.concat([pd.read_csv(f) for f in JALJED], ignore_index=True).sort_values("t_wall_ns")
side = side_osa()
K = jarjesta(pd.DataFrame([jaotus(f, jalg, side) for f in sorted(KATSED.glob("*.parquet"))]))
print(f"Kehtivaid katseid: {int(K['Kehtiv'].sum())} / {len(K)}")
K = K[K["Kehtiv"]].reset_index(drop=True)  # kehtetu katse (anduri rike) tehti uuesti ja jäetakse välja

osad = ["Anduri töötlus, ms", "Side (mediaan), ms", "Töötlus arvutis, ms", "Silumine, ms", "Liigese reageerimine, ms"]
T53 = K.groupby(["Sidearhitektuur", "Tingimus"], sort=False)[osad + ["Side P99, ms"]].median().reset_index()
T53["Kokku, ms"] = T53[osad].sum(axis=1)
T53["Side osa, %"] = 100 * T53["Side (mediaan), ms"] / T53["Kokku, ms"]
T53["Kokku side P99 korral, ms"] = T53["Kokku, ms"] - T53["Side (mediaan), ms"] + T53["Side P99, ms"]
T53["Side osa P99 korral, %"] = 100 * T53["Side P99, ms"] / T53["Kokku side P99 korral, ms"]
T53 = jarjesta(T53)
T53 = pd.concat([T53[T53["Tingimus"] == "puhas"], T53[T53["Tingimus"] == "koormatud"]])  # nagu tabelis 5.3

# Kruskal-Wallise test: kas osad erinevad sidearhitektuuride vahel (puhas tingimus, 3 kordust)
p = K[K["Tingimus"] == "puhas"]
KW = pd.DataFrame([{"Osa": o, "p": kruskal(*[x[o].values for _, x in p.groupby("Sidearhitektuur")]).pvalue}
                   for o in ["Töötlus arvutis, ms", "Silumine, ms", "Liigese reageerimine, ms"]])

L41 = K[["Sidearhitektuur", "Tingimus", "Kordus", "Analüüsiaken, s", "Väikseim anduri sagedus, Hz",
         "Liiges piirangu juures, %", "Väikseim korrelatsioon", "Simulatsiooni kiirus reaalajast"]]
L42 = K[["Sidearhitektuur", "Tingimus", "Kordus", "Anduri töötlus, ms", "Töötlus arvutis, ms",
         "Silumine, ms", "Liigese reageerimine, ms"]]

print("\nTabel 5.3\n", T53.round(1).to_string(index=False))
print("\nKruskal-Wallis\n", KW.round(3).to_string(index=False))
salvesta({"tabel_5_3": T53.round(3), "kruskal_wallis": KW.round(3), "L4_1": L41.round(2),
          "L4_2": L42.round(2), "kordused": K.round(3)}, "a2_viivituse_jaotus")
