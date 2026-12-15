"""Signal processing helpers: voltage scaling, edge trigger, measurements, and FFT."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal, Optional, Tuple

import numpy as np

ADC_MAX = 4095.0
VREF_VOLTS = 3.3


@dataclass(slots=True)
class Measurements:
    v_min: float
    v_max: float
    v_pp: float
    v_avg: float
    freq_hz: Optional[float]


def raw_to_volts(samples_raw: np.ndarray, vref: float = VREF_VOLTS) -> np.ndarray:
    return samples_raw.astype(np.float64) * (vref / ADC_MAX)


def find_trigger_index(
    volts: np.ndarray,
    level: float,
    edge: Literal["rising", "falling"] = "rising",
    pre_trigger: int = 0,
    window_len: Optional[int] = None,
) -> Optional[int]:
    """Return the first index crossing `level` that allows a full display window."""
    n = volts.size
    if n < 4:
        return None

    start = max(1, pre_trigger)
    end = n if window_len is None else min(n, n - (window_len - pre_trigger) + 1)
    if end <= start:
        return None

    prev_s = volts[start - 1 : end - 1]
    curr_s = volts[start:end]

    if edge == "rising":
        hits = np.flatnonzero((prev_s < level) & (curr_s >= level))
    else:
        hits = np.flatnonzero((prev_s > level) & (curr_s <= level))

    if hits.size == 0:
        return None
    return int(hits[0] + start)


def slice_triggered(
    volts: np.ndarray,
    window_len: int,
    level: float,
    edge: Literal["rising", "falling"] = "rising",
    enabled: bool = True,
) -> Tuple[np.ndarray, bool]:
    """Slice a stable triggered window of `window_len` samples."""
    if volts.size <= window_len:
        return volts, False

    if not enabled:
        return volts[:window_len], False

    pre = window_len // 4
    idx = find_trigger_index(volts, level=level, edge=edge, pre_trigger=pre, window_len=window_len)
    if idx is None:
        return volts[:window_len], False

    start = idx - pre
    return volts[start : start + window_len], True


def compute_measurements(volts: np.ndarray, sample_rate_hz: int) -> Measurements:
    """Compute basic amplitude stats and fundamental frequency via hysteresis zero-crossing."""
    if volts.size == 0:
        return Measurements(0.0, 0.0, 0.0, 0.0, None)

    v_min = float(np.min(volts))
    v_max = float(np.max(volts))
    v_pp = v_max - v_min
    v_avg = float(np.mean(volts))

    freq_hz: Optional[float] = None
    if v_pp > 0.05 and volts.size >= 8:
        mid = 0.5 * (v_max + v_min)
        hyst = 0.08 * v_pp
        high_th = mid + hyst
        low_th = mid - hyst

        # Find rising crossings with hysteresis to suppress noise
        armed = volts[0] < low_th
        crossings = []
        for i in range(1, volts.size):
            v = volts[i]
            if not armed:
                if v < low_th:
                    armed = True
            elif v >= high_th:
                # Linear interpolation around `mid`
                v_prev = volts[i - 1]
                frac = (mid - v_prev) / (v - v_prev) if v != v_prev else 0.0
                crossings.append((i - 1) + frac)
                armed = False

        if len(crossings) >= 2:
            periods = np.diff(crossings)
            avg_period_samples = float(np.median(periods)) if periods.size >= 2 else float(periods[0])
            if avg_period_samples > 0:
                freq_hz = float(sample_rate_hz) / avg_period_samples

    return Measurements(v_min=v_min, v_max=v_max, v_pp=v_pp, v_avg=v_avg, freq_hz=freq_hz)


def compute_fft(volts: np.ndarray, sample_rate_hz: int) -> Tuple[np.ndarray, np.ndarray]:
    """Compute single-sided Hann-windowed magnitude spectrum (Hz, dBV)."""
    n = volts.size
    if n < 16:
        return np.zeros(0), np.zeros(0)

    ac = volts - np.mean(volts)
    window = np.hanning(n)
    coherent_gain = np.sum(window) / 2.0
    spectrum = np.fft.rfft(ac * window)
    mag = np.abs(spectrum) / coherent_gain
    mag_db = 20.0 * np.log10(np.maximum(mag, 1e-6))
    freqs = np.fft.rfftfreq(n, d=1.0 / float(sample_rate_hz))
    return freqs, mag_db
