"""Binary frame protocol (v0.1) for STM32 Virtual Scope."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List

import numpy as np

SOF_MCU_TO_PC = b"\xAA\x55"
SOF_PC_TO_MCU = b"\x55\xAA"

FRAME_TYPE_ANALOG = 0x01

CMD_SET_SAMPLE_RATE = 0x01
CMD_SINGLE_CAPTURE = 0x02
CMD_START_CONTINUOUS = 0x03
CMD_STOP = 0x04

MAX_SAMPLES = 4096
HEADER_FMT = "<BBII"  # unused directly; see exact format below
_ANALOG_HDR_FMT = "<BBIH"  # type(u8), seq(u8), sample_rate_hz(u32), count(u16)
_ANALOG_HDR_SIZE = struct.calcsize(_ANALOG_HDR_FMT)  # 8 bytes


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(slots=True)
class AnalogFrame:
    seq: int
    sample_rate_hz: int
    samples_raw: np.ndarray  # dtype uint16, 0..4095


def encode_analog_frame(seq: int, sample_rate_hz: int, samples_raw: np.ndarray) -> bytes:
    """Pack an analog waveform frame (used by mock generator and unit tests)."""
    arr = np.asarray(samples_raw, dtype="<u2")
    count = int(arr.size)
    if count == 0 or count > MAX_SAMPLES:
        raise ValueError(f"Sample count must be in 1..{MAX_SAMPLES}, got {count}")
    body = struct.pack(_ANALOG_HDR_FMT, FRAME_TYPE_ANALOG, seq & 0xFF, int(sample_rate_hz), count) + arr.tobytes()
    crc = crc16_ccitt(body)
    return SOF_MCU_TO_PC + body + struct.pack("<H", crc)


def encode_command(cmd: int, arg: bytes = b"") -> bytes:
    """Pack a PC -> MCU control command frame."""
    if len(arg) > 16:
        raise ValueError("Command argument length exceeds 16 bytes")
    body = struct.pack("<BB", cmd & 0xFF, len(arg)) + arg
    crc = crc16_ccitt(body)
    return SOF_PC_TO_MCU + body + struct.pack("<H", crc)


def cmd_set_sample_rate(sample_rate_hz: int) -> bytes:
    return encode_command(CMD_SET_SAMPLE_RATE, struct.pack("<I", int(sample_rate_hz)))


def cmd_single_capture() -> bytes:
    return encode_command(CMD_SINGLE_CAPTURE)


def cmd_start_continuous() -> bytes:
    return encode_command(CMD_START_CONTINUOUS)


def cmd_stop() -> bytes:
    return encode_command(CMD_STOP)


class FrameParser:
    """Streaming parser that handles partial reads, concatenated frames, and corrupted bytes."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.invalid_headers = 0

    def feed(self, chunk: bytes) -> List[AnalogFrame]:
        self._buf.extend(chunk)
        frames: List[AnalogFrame] = []

        while True:
            sof_idx = self._buf.find(SOF_MCU_TO_PC)
            if sof_idx == -1:
                # Keep trailing 0xAA in case SOF spans across two chunks
                if len(self._buf) > 1:
                    del self._buf[:-1]
                break

            if sof_idx > 0:
                del self._buf[:sof_idx]

            # Need at least SOF (2) + header (8)
            if len(self._buf) < 2 + _ANALOG_HDR_SIZE:
                break

            frame_type, seq, sample_rate_hz, count = struct.unpack_from(_ANALOG_HDR_FMT, self._buf, 2)
            if frame_type != FRAME_TYPE_ANALOG or count == 0 or count > MAX_SAMPLES:
                self.invalid_headers += 1
                del self._buf[:2]
                continue

            total_len = 2 + _ANALOG_HDR_SIZE + count * 2 + 2
            if len(self._buf) < total_len:
                break

            with memoryview(self._buf) as mv:
                actual_crc = crc16_ccitt(mv[2 : total_len - 2])
            expected_crc = struct.unpack_from("<H", self._buf, total_len - 2)[0]

            if actual_crc != expected_crc:
                self.crc_errors += 1
                del self._buf[:2]
                continue

            payload_start = 2 + _ANALOG_HDR_SIZE
            samples = np.frombuffer(
                self._buf, dtype="<u2", count=count, offset=payload_start
            ).copy()
            del self._buf[:total_len]
            frames.append(AnalogFrame(seq=seq, sample_rate_hz=sample_rate_hz, samples_raw=samples))

        return frames
