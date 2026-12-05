# -*- coding: utf-8 -*-
"""Käivitab kõik analüüsiskriptid järjest: tabelid (a1-a3) ja joonised (a4).

Kasutamine:  python kaivita_koik.py
Tulemused tekivad kausta analuus/valjund.
"""
import runpy
from pathlib import Path

for skript in ("a1_side_tasand.py", "a2_viivituse_jaotus.py", "a3_ohutuskiht.py", "a4_joonised.py"):
    print(f"\n===== {skript} =====")
    runpy.run_path(str(Path(__file__).resolve().parent / skript), run_name="__main__")
