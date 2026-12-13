"""Binary frame protocol (v0.2) for STM32 Virtual Scope (Oscilloscope + 8-CH Logic Analyzer)."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Union

import numpy as np

SOF_MCU_TO_PC = b"\xAA\x55"
SOF_PC_TO_MCU = b"\x55\xAA"

FRAME_TYPE_ANALOG = 0x01
FRAME_TYPE_LOGIC = 0x02

CMD_SET_SAMPLE_RATE = 0x01
CMD_SINGLE_CAPTURE = 0x02
CMD_START_CONTINUOUS = 0x03
CMD_STOP = 0x04
CMD_SET_MODE = 0x05

MODE_OSC = 0x00
MODE_LOGIC_PASSIVE = 0x01
MODE_LOGIC_DEMO = 0x02

MAX_SAMPLES = 4096
_HDR_FMT = "<BBIH"  # type(u8), seq(u8), sample_rate_hz(u32), count(u16)
_HDR_SIZE = struct.calcsize(_HDR_FMT)  # 8 bytes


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


@dataclass(slots=True)
class LogicFrame:
    seq: int
    sample_rate_hz: int
    samples_bits: np.ndarray  # dtype uint8, bit 0..7 = CH0(PB8)..CH7(PB15)


ScopeFrame = Union[AnalogFrame, LogicFrame]


def encode_analog_frame(seq: int, sample_rate_hz: int, samples_raw: np.ndarray) -> bytes:
    """Pack an analog waveform frame (used by mock generator and unit tests)."""
    arr = np.asarray(samples_raw, dtype="<u2")
    count = int(arr.size)
    if count == 0 or count > MAX_SAMPLES:
        raise ValueError(f"Sample count must be in 1..{MAX_SAMPLES}, got {count}")
    body = struct.pack(_HDR_FMT, FRAME_TYPE_ANALOG, seq & 0xFF, int(sample_rate_hz), count) + arr.tobytes()
    crc = crc16_ccitt(body)
    return SOF_MCU_TO_PC + body + struct.pack("<H", crc)


def encode_logic_frame(seq: int, sample_rate_hz: int, samples_bits: np.ndarray) -> bytes:
    """Pack an 8-channel logic analyzer frame."""
    arr = np.asarray(samples_bits, dtype=np.uint8)
    count = int(arr.size)
    if count == 0 or count > MAX_SAMPLES:
        raise ValueError(f"Sample count must be in 1..{MAX_SAMPLES}, got {count}")
    body = struct.pack(_HDR_FMT, FRAME_TYPE_LOGIC, seq & 0xFF, int(sample_rate_hz), count) + arr.tobytes()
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


def cmd_set_mode(mode: int) -> bytes:
    return encode_command(CMD_SET_MODE, struct.pack("<B", int(mode) & 0xFF))


class FrameParser:
    """Streaming parser that handles partial reads, concatenated frames, and corrupted bytes."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.invalid_headers = 0

    def feed(self, chunk: bytes) -> List[ScopeFrame]:
        self._buf.extend(chunk)
        frames: List[ScopeFrame] = []

        while True:
            sof_idx = self._buf.find(SOF_MCU_TO_PC)
            if sof_idx == -1:
                if len(self._buf) > 1:
                    del self._buf[:-1]
                break

            if sof_idx > 0:
                del self._buf[:sof_idx]

            if len(self._buf) < 2 + _HDR_SIZE:
                break

            frame_type, seq, sample_rate_hz, count = struct.unpack_from(_HDR_FMT, self._buf, 2)
            if frame_type == FRAME_TYPE_ANALOG:
                elem_bytes = 2
            elif frame_type == FRAME_TYPE_LOGIC:
                elem_bytes = 1
            else:
                self.invalid_headers += 1
                del self._buf[:2]
                continue

            if count == 0 or count > MAX_SAMPLES:
                self.invalid_headers += 1
                del self._buf[:2]
                continue

            payload_bytes = count * elem_bytes
            total_len = 2 + _HDR_SIZE + payload_bytes + 2
            if len(self._buf) < total_len:
                break

            with memoryview(self._buf) as mv:
                actual_crc = crc16_ccitt(mv[2 : total_len - 2])
            expected_crc = struct.unpack_from("<H", self._buf, total_len - 2)[0]

            if actual_crc != expected_crc:
                self.crc_errors += 1
                del self._buf[:2]
                continue

            payload_start = 2 + _HDR_SIZE
            if frame_type == FRAME_TYPE_ANALOG:
                samples = np.frombuffer(self._buf, dtype="<u2", count=count, offset=payload_start).copy()
                frames.append(AnalogFrame(seq=seq, sample_rate_hz=sample_rate_hz, samples_raw=samples))
            else:
                bits = np.frombuffer(self._buf, dtype=np.uint8, count=count, offset=payload_start).copy()
                frames.append(LogicFrame(seq=seq, sample_rate_hz=sample_rate_hz, samples_bits=bits))

            del self._buf[:total_len]

        return frames
