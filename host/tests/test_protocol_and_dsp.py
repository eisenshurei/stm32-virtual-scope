"""Unit tests for binary frame protocol and DSP helpers."""

from __future__ import annotations

from types import SimpleNamespace
import unittest

import numpy as np

from scope.dsp import compute_fft, compute_measurements, raw_to_volts, slice_triggered
from scope.protocol import FrameParser, crc16_ccitt, encode_analog_frame
from scope.sources import MockSource, _port_priority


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


if __name__ == "__main__":
    unittest.main()
