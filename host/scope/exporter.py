"""CSV export helpers for analog oscilloscope and 8-channel logic analyzer frames."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np


def export_analog_csv(path: str | Path, sample_rate_hz: int, volts: np.ndarray) -> Path:
    """Export an analog waveform capture to UTF-8 CSV (index, time_ms, voltage_v)."""
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    dt_ms = 1000.0 / float(sample_rate_hz)
    with out.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["index", "time_ms", "voltage_v"])
        for i, v in enumerate(volts):
            writer.writerow([i, f"{i * dt_ms:.6f}", f"{float(v):.5f}"])
    return out


def export_logic_csv(path: str | Path, sample_rate_hz: int, samples_bits: np.ndarray) -> Path:
    """Export an 8-channel logic capture to UTF-8 CSV (index, time_ms, ch0..ch7)."""
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    dt_ms = 1000.0 / float(sample_rate_hz)
    with out.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            ["index", "time_ms", "ch0_pb8", "ch1_pb9", "ch2_pb10", "ch3_pb11", "ch4_pb12", "ch5_pb13", "ch6_pb14", "ch7_pb15"]
        )
        for i, b in enumerate(samples_bits):
            bv = int(b)
            writer.writerow([i, f"{i * dt_ms:.6f}"] + [(bv >> ch) & 1 for ch in range(8)])
    return out
