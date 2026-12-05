# -*- coding: utf-8 -*-
"""Side tasandi seeria (alapeatükk 5.1): tabelid 5.1 ja 5.2 ning lisa 3 tabelid L3.1 ja L3.2.

Iga katse kohta arvutatakse lisaviivituse mediaan, P99, värin (standardhälve) ja suurim väärtus,
pakettide kadu, järjekorravead ning andmete vanus. Viie korduse koondamine:
  mediaan ja andmete keskmine vanus - korduste mediaan;
  P99 ja värin                     - korduste keskmine;
  suurim                           - korduste suurim.
Väljund: valjund/a1_side_tasand.xlsx
"""
import numpy as np
import pandas as pd

from yhine import KANAL, TINGIMUS, andmete_vanus, jarjesta, nimest, paarid, salvesta, side_tasandi_failid


def kadu_ja_jarjekord(path):
    """Kadunud paketid (USB kaudu saabunud, raadio kaudu saabumata) ja vales järjekorras paketid."""
    df = pd.read_parquet(path)
    df = df[(df["crc_ok"] == True) & (df["is_replay"] == True)]  # noqa: E712
    raadio = df[df["source"] == "radio"].sort_values("t_pc_recv_ns")
    usb = df[df["source"] == "usb"].drop_duplicates("packet_id")
    usb = usb[usb["packet_id"].between(raadio["packet_id"].min(), raadio["packet_id"].max())]
    kadunud = len(set(usb["packet_id"]) - set(raadio["packet_id"]))
    pid = raadio["packet_id"].to_numpy()
    vales = int((pid[1:] <= np.maximum.accumulate(pid)[:-1]).sum())
    return kadunud, vales


read = []
for f in side_tasandi_failid():
    kanal, ting, kordus = nimest(f)
    d = paarid(f)["delta_ms"]
    kadunud, vales = kadu_ja_jarjekord(f)
    v = andmete_vanus(f)
    read.append({"Sidearhitektuur": KANAL[kanal], "Tingimus": TINGIMUS[ting], "Kordus": kordus,
                 "Pakette, tk": len(d), "Mediaan, ms": d.median(), "P99, ms": d.quantile(0.99),
                 "Värin, ms": d.std(), "Suurim, ms": d.max(), "Kadunud, tk": kadunud,
                 "Järjekorravead, tk": vales, "Vanus keskmine, ms": v["keskmine"],
                 "Vanus P99, ms": v["p99"], "Vanus suurim, ms": v["suurim"]})
K = jarjesta(pd.DataFrame(read))
print(f"Katseid: {len(K)}, kadunud pakette kokku: {K['Kadunud, tk'].sum()}, "
      f"järjekorravigu kokku: {K['Järjekorravead, tk'].sum()}")

# Tabel L3.1 ja L3.2: iga kordus eraldi
L31 = K[["Sidearhitektuur", "Tingimus", "Kordus", "Pakette, tk", "Mediaan, ms", "P99, ms", "Värin, ms", "Suurim, ms"]]
L32 = K[["Sidearhitektuur", "Tingimus", "Kordus", "Vanus keskmine, ms", "Vanus P99, ms", "Vanus suurim, ms"]]

# Tabelid 5.1 ja 5.2: viie korduse koondtulemus
g = K.groupby(["Sidearhitektuur", "Tingimus"], sort=False)
T51 = g.agg(**{"Mediaan, ms": ("Mediaan, ms", "median"), "P99, ms": ("P99, ms", "mean"),
               "P99 min": ("P99, ms", "min"), "P99 max": ("P99, ms", "max"),
               "Värin, ms": ("Värin, ms", "mean"), "Suurim, ms": ("Suurim, ms", "max")}).reset_index()
T51["P99 vahemik, ms"] = (T51["P99 min"].round().astype(int).astype(str) + "-"
                          + T51["P99 max"].round().astype(int).astype(str))
T51 = T51[["Sidearhitektuur", "Tingimus", "Mediaan, ms", "P99, ms", "P99 vahemik, ms", "Värin, ms", "Suurim, ms"]]
T52 = g.agg(**{"Keskmine, ms": ("Vanus keskmine, ms", "median"), "P99, ms": ("Vanus P99, ms", "mean"),
               "Suurim, ms": ("Vanus suurim, ms", "max")}).reset_index()

print("\nTabel 5.1\n", T51.round(1).to_string(index=False))
print("\nTabel 5.2\n", T52.round(1).to_string(index=False))
salvesta({"tabel_5_1": T51.round(3), "tabel_5_2": T52.round(3),
          "L3_1": L31.round(2), "L3_2": L32.round(2), "kordused": K.round(3)}, "a1_side_tasand")
