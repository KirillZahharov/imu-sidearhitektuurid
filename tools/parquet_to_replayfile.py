#!/usr/bin/env python3
"""
Teisendab salvestatud katse (Parquet) kaheks taasesituse failiks, üks kummalegi andurile
(lõputöö alapeatükk 3.2).

Salvestatud näidud saabusid ebaühtlaste vahedega, seetõttu võetakse ühtlase sammu
(vaikimisi 20 ms ehk 50 Hz) iga ajahetke jaoks lähim salvestatud näit. Mõlemad failid
lõigatakse sama pikaks, et andurite taasesitus püsiks ajaliselt kooskõlas.

Faili vorming (little-endian):
  päis 16 baiti: b"BRPF", versioon (1), 3 reservbaiti, näitude arv (uint32), samm us (uint32)
  iga näit 16 baiti: qi, qj, qk, qr (float32)

Kasutamine:
    python tools/parquet_to_replayfile.py proov_1.parquet --out-dir firmware/sensor_pio/data
"""
from __future__ import annotations

import argparse
import struct
from pathlib import Path

import numpy as np
import pandas as pd

MAGIC = b"BRPF"
FORMAT_VERSION = 1
HEADER_FMT = "<4sBBBBII"
SAMPLE_FMT = "<ffff"


def resample_sensor(g: pd.DataFrame, sensor_id: int, interval_us: int) -> np.ndarray:
    s = g[g["sensor_id"] == sensor_id].sort_values("t_pc_recv_ns")
    if len(s) < 2:
        raise ValueError(f"sensor_id={sensor_id}: liiga vähe näite ({len(s)})")

    t = s["t_pc_recv_ns"].to_numpy()
    q = s[["qi", "qj", "qk", "qr"]].to_numpy(dtype=np.float64)

    t0, t1 = t[0], t[-1]
    grid = np.arange(t0, t1, interval_us * 1000)  # interval_us -> ns

    # Lähim salvestatud näit iga ruudustiku ajahetke jaoks
    idx = np.searchsorted(t, grid)
    idx = np.clip(idx, 1, len(t) - 1)
    left, right = idx - 1, idx
    use_right = (grid - t[left]) > (t[right] - grid)
    nearest_idx = np.where(use_right, right, left)

    q_out = q[nearest_idx]
    norm = np.linalg.norm(q_out, axis=1, keepdims=True)
    q_out = q_out / norm

    return q_out.astype(np.float32)


def write_replay_file(path: Path, q_arr: np.ndarray, interval_us: int) -> None:
    with open(path, "wb") as f:
        f.write(struct.pack(HEADER_FMT, MAGIC, FORMAT_VERSION, 0, 0, 0,
                             len(q_arr), interval_us))
        for qi, qj, qk, qr in q_arr:
            f.write(struct.pack(SAMPLE_FMT, qi, qj, qk, qr))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("parquet", type=Path)
    ap.add_argument("--out-dir", type=Path, default=Path("."))
    ap.add_argument("--rate-hz", type=float, default=50.0)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    interval_us = int(round(1_000_000 / args.rate_hz))

    df = pd.read_parquet(args.parquet).sort_values("t_pc_recv_ns")

    # Mõlemad failid sama pikaks, et taasesitus ei läheks andurite vahel nihkesse.
    raw = {sensor_id: resample_sensor(df, sensor_id, interval_us)
           for sensor_id in (1, 2)}
    n_common = min(len(q) for q in raw.values())

    for sensor_id, name in [(1, "sensor1"), (2, "sensor2")]:
        q_arr = raw[sensor_id][:n_common]
        out_path = args.out_dir / f"replay_{name}.bin"
        write_replay_file(out_path, q_arr, interval_us)

        bad_norm = np.abs(np.linalg.norm(q_arr, axis=1) - 1.0).max()
        dur_s = len(q_arr) * interval_us / 1e6
        print(f"{name}: {out_path}  n={len(q_arr)}  kestus={dur_s:.2f}s  "
              f"intervall={interval_us}us ({args.rate_hz:.0f}Hz)  "
              f"max|norm-1|={bad_norm:.2e}  faili_suurus={out_path.stat().st_size}B")


if __name__ == "__main__":
    raise SystemExit(main())
