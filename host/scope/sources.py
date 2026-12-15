"""Data sources: Mock oscilloscope/logic generators and real UART serial receiver."""

from __future__ import annotations

import threading
import time
from typing import Callable, Literal, Optional

import numpy as np
import serial
import serial.tools.list_ports

from .dsp import ADC_MAX, VREF_VOLTS
from .protocol import (
    AnalogFrame,
    FrameParser,
    LogicFrame,
    ScopeFrame,
    encode_analog_frame,
    encode_logic_frame,
)

WaveformKind = Literal["sine", "triangle", "square"]


def _port_priority(port_info) -> tuple[int, str]:
    """Rank real USB-to-UART adapters (CH340, CP210x, FTDI, STLink) ahead of Bluetooth ports."""
    desc = f"{getattr(port_info, 'description', '')} {getattr(port_info, 'hwid', '')}".upper()
    device = getattr(port_info, "device", "")
    if "BLUETOOTH" in desc or "蓝牙" in desc or "BTHENUM" in desc:
        return (4, device)
    if any(k in desc for k in ("VID_1209", "STM32", "USB 串行设备", "USB SERIAL DEVICE")):
        return (0, device)
    if any(k in desc for k in ("CH340", "CH341", "CP210", "FTDI", "STLINK", "USB-SERIAL", "USB SERIAL")):
        return (1, device)
    if "USB" in desc:
        return (2, device)
    return (3, device)


def list_serial_ports() -> list[str]:
    ports = sorted(serial.tools.list_ports.comports(), key=_port_priority)
    return [p.device for p in ports]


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
        phase = self._phase + 2.0 * np.pi * self.signal_freq_hz * t
        self._phase = float((phase[-1] + 2.0 * np.pi * self.signal_freq_hz * 0.00037) % (2.0 * np.pi))

        if self.waveform == "sine":
            sig = np.sin(phase)
        elif self.waveform == "triangle":
            sig = (2.0 / np.pi) * np.arcsin(np.sin(phase))
        else:
            sig = np.where(np.sin(phase) >= 0.0, 1.0, -1.0)

        volts = 1.65 + 1.10 * sig + self._rng.normal(0.0, self.noise_v, size=n)
        volts = np.clip(volts, 0.0, VREF_VOLTS)
        raw = np.rint(volts * (ADC_MAX / VREF_VOLTS)).astype("<u2")

        wire_bytes = encode_analog_frame(self._seq, self.sample_rate_hz, raw)
        self._seq = (self._seq + 1) & 0xFF
        frames = self._parser.feed(wire_bytes)
        frame = frames[0]
        assert isinstance(frame, AnalogFrame)
        return frame


class MockLogicSource:
    """Generates realistic 8-channel logic frames with I2C OLED commands + UART 'STM32' + clock."""

    def __init__(self, sample_rate_hz: int = 500_000, frame_samples: int = 2048) -> None:
        self.sample_rate_hz = sample_rate_hz
        self.frame_samples = frame_samples
        self._seq = 0
        self._parser = FrameParser()

    def next_frame(self) -> LogicFrame:
        n = self.frame_samples
        sr = self.sample_rate_hz
        # Start with all 8 channels idle high
        scl = np.ones(n, dtype=np.uint8)
        sda = np.ones(n, dtype=np.uint8)
        uart = np.ones(n, dtype=np.uint8)

        # --- Synthesize UART 115200 bps "STM32" on CH2 ---
        spb = sr / 115200.0
        pos = int(0.00012 * sr)
        for byte_val in b"STM32":
            bits = [0] + [(byte_val >> b) & 1 for b in range(8)] + [1]
            for b in bits:
                end = min(n, int(round(pos + spb)))
                uart[int(round(pos)) : end] = b
                pos += spb
            pos += 0.5 * spb

        # --- Synthesize SPI Mode 0 W25Q64 JEDEC ID (TX 9F FF FF FF / RX FF EF 40 17) on CH4..CH7 ---
        spi_cs = np.ones(n, dtype=np.uint8)
        spi_sck = np.zeros(n, dtype=np.uint8)
        spi_miso = np.ones(n, dtype=np.uint8)
        spi_mosi = np.ones(n, dtype=np.uint8)

        spi_half = max(2, int(round(sr * 3.5e-6)))
        s_cur = int(0.00060 * sr)
        spi_tx = (0x9F, 0xFF, 0xFF, 0xFF)
        spi_rx = (0xFF, 0xEF, 0x40, 0x17)

        if s_cur + spi_half * 70 < n:
            cs_start = s_cur
            s_cur += spi_half * 2
            for tx_b, rx_b in zip(spi_tx, spi_rx):
                for bit_i in range(7, -1, -1):
                    mb = (tx_b >> bit_i) & 1
                    sb = (rx_b >> bit_i) & 1
                    # Low half
                    spi_sck[s_cur : s_cur + spi_half] = 0
                    spi_mosi[s_cur : s_cur + spi_half] = mb
                    spi_miso[s_cur : s_cur + spi_half] = sb
                    s_cur += spi_half
                    # High half (rising edge samples)
                    spi_sck[s_cur : s_cur + spi_half] = 1
                    spi_mosi[s_cur : s_cur + spi_half] = mb
                    spi_miso[s_cur : s_cur + spi_half] = sb
                    s_cur += spi_half
            spi_cs[cs_start : s_cur + spi_half * 2] = 0

        # --- Synthesize ~50 kHz I2C OLED transaction (0x3C W, 0x00, 0x81, 0xCF) on CH0/CH1 ---
        half = max(2, int(round(sr * 10e-6)))
        cur = int(0.00095 * sr)

        def emit_state(c: int, d: int, length: int) -> None:
            nonlocal cur
            end = min(n, cur + length)
            if cur < n:
                scl[cur:end] = c
                sda[cur:end] = d
            cur = end

        # START
        emit_state(1, 0, half)
        emit_state(0, 0, half)
        for bval in (0x78, 0x00, 0x81, 0xCF):
            for bit_i in range(7, -1, -1):
                bit = (bval >> bit_i) & 1
                emit_state(0, bit, half)
                emit_state(1, bit, half)
                emit_state(0, bit, half // 2)
            # ACK (SDA=0)
            emit_state(0, 0, half)
            emit_state(1, 0, half)
            emit_state(0, 0, half)
        # STOP
        emit_state(0, 0, half)
        emit_state(1, 0, half)
        emit_state(1, 1, half)

        ch3 = np.ones(n, dtype=np.uint8)
        packed = (
            (scl & 1)
            | ((sda & 1) << 1)
            | ((uart & 1) << 2)
            | ((ch3 & 1) << 3)
            | ((spi_cs & 1) << 4)
            | ((spi_sck & 1) << 5)
            | ((spi_miso & 1) << 6)
            | ((spi_mosi & 1) << 7)
        ).astype(np.uint8)

        wire = encode_logic_frame(self._seq, sr, packed)
        self._seq = (self._seq + 1) & 0xFF
        frame = self._parser.feed(wire)[0]
        assert isinstance(frame, LogicFrame)
        return frame


class SerialSource:
    """Background UART reader that parses incoming binary frames from STM32."""

    def __init__(
        self,
        port: str,
        baudrate: int = 921600,
        on_frame: Optional[Callable[[ScopeFrame], None]] = None,
        on_error: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.on_frame = on_frame
        self.on_error = on_error
        self.parser = FrameParser()
        self.dropped_frames = 0
        self._last_seq: Optional[int] = None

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
                chunk = self._ser.read(8192)
                if chunk:
                    for frame in self.parser.feed(chunk):
                        if self._last_seq is not None:
                            expected = (self._last_seq + 1) & 0xFF
                            if frame.seq != expected:
                                self.dropped_frames += (frame.seq - expected) & 0xFF
                        self._last_seq = frame.seq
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
