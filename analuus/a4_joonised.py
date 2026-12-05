# -*- coding: utf-8 -*-
"""Joonised 5.1 ja 5.2 skriptide a1 ja a2 väljundist (käivita need enne).

Joonis 5.1: lisaviivituse P99 puhtas ja koormatud tingimuses, tulpade kohal kasvutegur.
Joonis 5.2: viivituse jaotus roboti küünarliigeseni; viirutatud osa näitab lisa side P99 korral,
legendis iga osa vahemik üle sidearhitektuuride.
Väljund: valjund/joonis_5_1.(png|svg), valjund/joonis_5_2.(png|svg)
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

from yhine import JARJEKORD, VALJUND  # noqa: E402

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "svg.fonttype": "path"})
koma = lambda x, d=1: f"{x:.{d}f}".replace(".", ",")  # noqa: E731


def salvesta(fig, nimi):
    for laiend, lisa in (("svg", {}), ("png", {"dpi": 200})):
        fig.savefig(VALJUND / f"{nimi}.{laiend}", **lisa)
    print(f"Salvestatud: {VALJUND / nimi}.png ja .svg")


# ---------------------------------------------------------------- joonis 5.1
T51 = pd.read_excel(VALJUND / "a1_side_tasand.xlsx", sheet_name="tabel_5_1")
p99 = T51.pivot(index="Sidearhitektuur", columns="Tingimus", values="P99, ms").loc[JARJEKORD]
fig, ax = plt.subplots(figsize=(8, 4))
x = range(len(p99))
for nihe, ting, varv in ((-0.19, "puhas", "#b8b8b8"), (0.19, "koormatud", "#3c3c3c")):
    tulbad = ax.bar([i + nihe for i in x], p99[ting], width=0.36, color=varv, label=ting)
    for b, v in zip(tulbad, p99[ting]):
        ax.text(b.get_x() + b.get_width() / 2, v + 1, koma(v), ha="center", va="bottom", fontsize=8)
for i, (puhas, koorm) in enumerate(zip(p99["puhas"], p99["koormatud"])):
    ax.text(i, koorm + 6, "×" + koma(koorm / puhas), ha="center", fontsize=8, color="#555555")
ax.set_xticks(list(x), p99.index)
ax.set_ylabel("Lisaviivituse P99, ms")
ax.set_ylim(0, p99.values.max() * 1.25)
ax.yaxis.grid(True, color="#e6e6e6")
ax.set_axisbelow(True)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.legend(frameon=False, loc="upper left")
fig.tight_layout()
salvesta(fig, "joonis_5_1")

# ---------------------------------------------------------------- joonis 5.2
T53 = pd.read_excel(VALJUND / "a2_viivituse_jaotus.xlsx", sheet_name="tabel_5_3").iloc[::-1]
fig, ax = plt.subplots(figsize=(8.6, 3.9))
for i, (_, rr) in enumerate(T53.iterrows()):
    osad = [(rr["Anduri töötlus, ms"] + rr["Töötlus arvutis, ms"], "#e6e6e6"),
            (rr["Silumine, ms"], "#b8b8b8"), (rr["Liigese reageerimine, ms"], "#7a7a7a"),
            (rr["Side (mediaan), ms"], "#1a1a1a")]
    vasak = 0
    for laius, varv in osad:
        ax.barh(i, laius, left=vasak, color=varv, edgecolor="white", linewidth=0.6, height=0.62)
        vasak += laius
    lisa = rr["Side P99, ms"] - rr["Side (mediaan), ms"]
    ax.barh(i, lisa, left=vasak, color="white", edgecolor="#1a1a1a", hatch="////", linewidth=0.6, height=0.62)
    ax.text(vasak + lisa + 3, i,
            f"{rr['Kokku, ms']:.0f} ms (side {koma(rr['Side osa, %'])} %);  "
            f"P99 korral {rr['Kokku side P99 korral, ms']:.0f} ms (side {koma(rr['Side osa P99 korral, %'])} %)",
            va="center", fontsize=8)
ax.set_yticks(range(len(T53)), [f"{a}, {t}" for a, t in zip(T53["Sidearhitektuur"], T53["Tingimus"])])
ax.set_xlim(0, 470)
ax.set_xticks(range(0, 301, 50))
ax.spines["bottom"].set_bounds(0, 300)
ax.set_xlabel("Viivitus anduri liigutusest roboti küünarliigeseni, ms")
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
vahemik = lambda v: f"{v.min():.0f}-{v.max():.0f} ms"  # noqa: E731
andur_arvuti = T53["Anduri töötlus, ms"] + T53["Töötlus arvutis, ms"]
p99_lisa = T53["Side P99, ms"] - T53["Side (mediaan), ms"]
ax.legend(handles=[Patch(color="#e6e6e6", label=f"andur ja arvuti\n{vahemik(andur_arvuti)}"),
                   Patch(color="#b8b8b8", label=f"silumine\n{vahemik(T53['Silumine, ms'])}"),
                   Patch(color="#7a7a7a", label=f"liigese reageerimine\n{vahemik(T53['Liigese reageerimine, ms'])}"),
                   Patch(color="#1a1a1a", label=f"side, tavaline pakett\n{vahemik(T53['Side (mediaan), ms'])}"),
                   Patch(facecolor="white", edgecolor="#1a1a1a", hatch="////",
                         label=f"side lisa, hilinenud\npakett (P99): {vahemik(p99_lisa)}")],
          loc="upper center", bbox_to_anchor=(0.45, -0.17), ncol=5, frameon=False, fontsize=7.5, handlelength=1.4)
fig.tight_layout()
salvesta(fig, "joonis_5_2")
