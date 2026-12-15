"""Unit tests for binary frame protocol and DSP helpers."""

from __future__ import annotations

from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

from scope.decoders import decode_i2c, decode_spi, decode_uart, format_spi_summary
from scope.dsp import compute_fft, compute_measurements, raw_to_volts, slice_triggered
from scope.exporter import export_analog_csv, export_logic_csv
from scope.protocol import (
    FrameParser,
    InfoFrame,
    LogicFrame,
    crc16_ccitt,
    encode_analog_frame,
    encode_info_frame,
    encode_logic_frame,
)
from scope.sources import MockLogicSource, MockSource, _port_priority


class ProtocolAndDspTests(unittest.TestCase):
    def test_crc16_standard_vector(self) -> None:
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_parser_handles_noise_fragmentation_and_concatenation(self) -> None:
        s1 = np.arange(128, dtype="<u2")
        s2 = np.arange(256, dtype="<u2") * 4
        f1 = encode_analog_frame(seq=7, sample_rate_hz=100_000, samples_raw=s1)
        f2 = encode_analog_frame(seq=8, sample_rate_hz=50_000, samples_raw=s2)

        # Corrupt a copy of f1 to verify CRC rejection and recovery
        bad = bytearray(f1)
        bad[-3] ^= 0xFF

        stream = b"\x00\xAA\x12garbage" + bytes(bad) + f1 + f2
        parser = FrameParser()
        got = []
        # Feed 17 bytes at a time to simulate arbitrary UART chunking
        for i in range(0, len(stream), 17):
            got.extend(parser.feed(stream[i : i + 17]))

        self.assertEqual(parser.crc_errors, 1)
        self.assertEqual(len(got), 2)
        self.assertEqual(got[0].seq, 7)
        self.assertEqual(got[0].sample_rate_hz, 100_000)
        np.testing.assert_array_equal(got[0].samples_raw, s1)
        self.assertEqual(got[1].seq, 8)
        np.testing.assert_array_equal(got[1].samples_raw, s2)

    def test_mock_trigger_measurement_and_fft(self) -> None:
        src = MockSource(
            sample_rate_hz=100_000,
            frame_samples=1024,
            signal_freq_hz=1000.0,
            waveform="sine",
            noise_v=0.005,
        )
        frame = src.next_frame()
        volts = raw_to_volts(frame.samples_raw)

        windowed, triggered = slice_triggered(volts, window_len=512, level=1.65, edge="rising")
        self.assertTrue(triggered)
        self.assertEqual(windowed.size, 512)

        meas = compute_measurements(volts, frame.sample_rate_hz)
        self.assertIsNotNone(meas.freq_hz)
        assert meas.freq_hz is not None
        self.assertLess(abs(meas.freq_hz - 1000.0) / 1000.0, 0.01)  # < 1% error
        self.assertAlmostEqual(meas.v_pp, 2.20, delta=0.10)

        freqs, mag_db = compute_fft(volts, frame.sample_rate_hz)
        peak_freq = freqs[int(np.argmax(mag_db))]
        self.assertLess(abs(peak_freq - 1000.0), 120.0)

    def test_usb_serial_port_prioritized_over_bluetooth(self) -> None:
        ports = [
            SimpleNamespace(device="COM4", description="蓝牙链接上的标准串行 (COM4)", hwid="BTHENUM\\..."),
            SimpleNamespace(device="COM3", description="Standard Serial over Bluetooth link (COM3)", hwid="BTHENUM\\..."),
            SimpleNamespace(device="COM5", description="USB-SERIAL CH340 (COM5)", hwid="USB\\VID_1A86&PID_7523"),
        ]
        ordered = [p.device for p in sorted(ports, key=_port_priority)]
        self.assertEqual(ordered[0], "COM5")

    def test_logic_frame_and_i2c_uart_decoders(self) -> None:
        src = MockLogicSource(sample_rate_hz=500_000, frame_samples=2048)
        frame = src.next_frame()
        self.assertIsInstance(frame, LogicFrame)
        self.assertEqual(frame.samples_bits.size, 2048)

        # Verify I2C decoding of OLED probe (0x3C W -> 0x00 -> 0x81 -> 0xCF, all ACK)
        scl = (frame.samples_bits >> 0) & 1
        sda = (frame.samples_bits >> 1) & 1
        events = decode_i2c(scl, sda)
        labels = [e.label for e in events]
        self.assertEqual(labels, ["S", "0x3C W ACK", "0x00 ACK", "0x81 ACK", "0xCF ACK", "P"])

        # Verify UART decoding of "STM32" @ 115200 bps on CH2
        uart_bits = (frame.samples_bits >> 2) & 1
        decoded = decode_uart(uart_bits, frame.sample_rate_hz, baudrate=115200)
        text = "".join(chr(b.value) for b in decoded)
        self.assertEqual(text, "STM32")
        self.assertTrue(all(b.framing_ok for b in decoded))

        # Verify SPI Mode 0 decoding of W25Q64 JEDEC ID (TX 9F FF FF FF / RX FF EF 40 17) on CH4..CH7
        spi_bytes = decode_spi(
            (frame.samples_bits >> 4) & 1,
            (frame.samples_bits >> 5) & 1,
            (frame.samples_bits >> 6) & 1,
            (frame.samples_bits >> 7) & 1,
        )
        self.assertEqual([b.mosi for b in spi_bytes], [0x9F, 0xFF, 0xFF, 0xFF])
        self.assertEqual([b.miso for b in spi_bytes], [0xFF, 0xEF, 0x40, 0x17])
        self.assertIn("Winbond W25Q64!", format_spi_summary(spi_bytes))

        # Verify streaming parser decodes LogicFrame round-trip
        wire = encode_logic_frame(seq=42, sample_rate_hz=500_000, samples_bits=frame.samples_bits)
        parser = FrameParser()
        got = parser.feed(wire[:100]) + parser.feed(wire[100:])
        self.assertEqual(len(got), 1)
        self.assertIsInstance(got[0], LogicFrame)
        self.assertEqual(got[0].seq, 42)

    def test_csv_exporters_write_valid_tables(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            a_path = export_analog_csv(Path(td) / "osc.csv", 100_000, np.array([0.0, 1.65, 3.3]))
            a_lines = a_path.read_text(encoding="utf-8").strip().splitlines()
            self.assertEqual(a_lines[0], "index,time_ms,voltage_v")
            self.assertEqual(len(a_lines), 4)
            self.assertIn("1.65000", a_lines[2])

            l_path = export_logic_csv(Path(td) / "logic.csv", 500_000, np.array([0x05, 0xAA], dtype=np.uint8))
            l_lines = l_path.read_text(encoding="utf-8").strip().splitlines()
            self.assertTrue(l_lines[0].startswith("index,time_ms,ch0_pb8"))
            self.assertEqual(len(l_lines), 3)
            self.assertTrue(l_lines[1].endswith(",1,0,1,0,0,0,0,0"))

    def test_info_frame_vrefint_round_trip(self) -> None:
        wire = encode_info_frame(seq=9, sample_rate_hz=100_000, ver=(1, 2, 0), vdda_mv=3284, free_heap=3512)
        parser = FrameParser()
        got = parser.feed(wire[:7]) + parser.feed(wire[7:])
        self.assertEqual(len(got), 1)
        self.assertIsInstance(got[0], InfoFrame)
        info = got[0]
        assert isinstance(info, InfoFrame)
        self.assertEqual(info.version_str, "v1.2.0")
        self.assertAlmostEqual(info.vdda_volts, 3.284, places=3)
        self.assertEqual(info.free_heap, 3512)


if __name__ == "__main__":
    unittest.main()
