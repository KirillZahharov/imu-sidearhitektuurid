"""Katse logi: andmed Parquet-faili, metaandmed JSON-faili (sama nimega)."""

from __future__ import annotations

import csv
import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path


@dataclass
class RunMetadata:
    run_id: str
    channel_id: int
    channel_name: str
    mode: str = "LIVE"
    sensor_ids: list[int] = field(default_factory=lambda: [1])
    distance_m: float = 1.0
    background_load: str = "clean"
    sample_rate_hz: int = 100
    payload_bytes: int = 36


def make_run_id(channel_id: int, distance_m: float, background_load: str, rep: int) -> str:
    """Nt 2026-11-17T14-40-11_ch1_d1m_clean_r01 (Windows ei luba failinimes koolonit)."""
    ts = time.strftime("%Y-%m-%dT%H-%M-%S", time.localtime())
    d = f"d{distance_m:g}m".replace(".", "_")
    return f"{ts}_ch{channel_id}_{d}_{background_load}_r{rep:02d}"


class RunLogger:
    """Kogub katse read mällu ja kirjutab need katse lõpus faili."""

    def __init__(self, meta: RunMetadata, out_dir: Path) -> None:
        self.meta = meta
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self._rows: list[dict] = []

    def add_row(self, row: dict) -> None:
        self._rows.append(row)

    def __len__(self) -> int:
        return len(self._rows)

    def close(self) -> tuple[Path, Path]:
        import pandas as pd

        parquet_path = self.out_dir / f"{self.meta.run_id}.parquet"
        json_path = self.out_dir / f"{self.meta.run_id}.json"
        pd.DataFrame(self._rows).to_parquet(parquet_path, index=False)
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(asdict(self.meta), f, ensure_ascii=False, indent=2)
        return parquet_path, json_path

    def rows_to_csv_fallback(self, path: Path) -> Path:
        """Varukoopia CSV-faili, kui Parquet-faili kirjutamine ebaõnnestub."""
        path = Path(path)
        with open(path, "w", newline="", encoding="utf-8") as f:
            if self._rows:
                writer = csv.DictWriter(f, fieldnames=list(self._rows[0].keys()))
                writer.writeheader()
                writer.writerows(self._rows)
        return path
