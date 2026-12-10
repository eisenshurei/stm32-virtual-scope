"""Data sources: Mock waveform generator and real UART serial receiver."""

from __future__ import annotations

import threading
import time
from typing import Callable, Literal, Optional

import numpy as np
import serial
import serial.tools.list_ports

from .dsp import ADC_MAX, VREF_VOLTS
from .protocol import AnalogFrame, FrameParser, encode_analog_frame

WaveformKind = Literal["sine", "triangle", "square"]


def list_serial_ports() -> list[str]:
    return [p.device for p in serial.tools.list_ports.comports()]


class MockSource:
    """Generates realistic 12-bit ADC frames and pushes them through the real binary protocol."""

    def __init__(
        self,
        sample_rate_hz: int = 100_000,
        frame_samples: int = 1024,
        signal_freq_hz: float = 1000.0,
        waveform: WaveformKind = "sine",
        noise_v: float = 0.015,
    ) -> None:
        self.sample_rate_hz = sample_rate_hz
        self.frame_samples = frame_samples
        self.signal_freq_hz = signal_freq_hz
        self.waveform: WaveformKind = waveform
        self.noise_v = noise_v

        self._seq = 0
        self._phase = 0.0
        self._parser = FrameParser()
        self._rng = np.random.default_rng(42)

    def next_frame(self) -> AnalogFrame:
        n = self.frame_samples
        t = np.arange(n, dtype=np.float64) / float(self.sample_rate_hz)
        # Advance phase non-coherently so untriggered waveform drifts naturally
        phase = self._phase + 2.0 * np.pi * self.signal_freq_hz * t
        self._phase = float((phase[-1] + 2.0 * np.pi * self.signal_freq_hz * 0.00037) % (2.0 * np.pi))

        if self.waveform == "sine":
            sig = np.sin(phase)
        elif self.waveform == "triangle":
            sig = (2.0 / np.pi) * np.arcsin(np.sin(phase))
        else:  # square
            sig = np.where(np.sin(phase) >= 0.0, 1.0, -1.0)

        volts = 1.65 + 1.10 * sig + self._rng.normal(0.0, self.noise_v, size=n)
        volts = np.clip(volts, 0.0, VREF_VOLTS)
        raw = np.rint(volts * (ADC_MAX / VREF_VOLTS)).astype("<u2")

        wire_bytes = encode_analog_frame(self._seq, self.sample_rate_hz, raw)
        self._seq = (self._seq + 1) & 0xFF
        frames = self._parser.feed(wire_bytes)
        return frames[0]


class SerialSource:
    """Background UART reader that parses incoming binary frames from STM32."""

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        on_frame: Optional[Callable[[AnalogFrame], None]] = None,
        on_error: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.on_frame = on_frame
        self.on_error = on_error
        self.parser = FrameParser()

        self._ser: Optional[serial.Serial] = None
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def write(self, data: bytes) -> None:
        if self._ser and self._ser.is_open:
            self._ser.write(data)

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        if self._ser and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def _run(self) -> None:
        assert self._ser is not None
        while not self._stop_evt.is_set():
            try:
                chunk = self._ser.read(4096)
                if chunk:
                    for frame in self.parser.feed(chunk):
                        if self.on_frame:
                            self.on_frame(frame)
            except serial.SerialException as exc:
                if self.on_error:
                    self.on_error(str(exc))
                break
            except Exception as exc:
                if self.on_error:
                    self.on_error(str(exc))
                time.sleep(0.05)
