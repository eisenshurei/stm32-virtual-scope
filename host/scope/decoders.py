"""Protocol decoders for 8-channel logic analyzer (I2C & UART)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np


@dataclass(slots=True)
class I2CEvent:
    kind: str  # "START", "ADDR", "DATA", "STOP"
    start_idx: int
    end_idx: int
    label: str
    value: Optional[int] = None
    ack: Optional[bool] = None


@dataclass(slots=True)
class UARTByte:
    start_idx: int
    end_idx: int
    value: int
    framing_ok: bool

    @property
    def label(self) -> str:
        if 32 <= self.value <= 126:
            return f"'{chr(self.value)}' (0x{self.value:02X})"
        return f"0x{self.value:02X}"


@dataclass(slots=True)
class SPIByte:
    start_idx: int
    end_idx: int
    mosi: int
    miso: int

    @property
    def label(self) -> str:
        return f"T:{self.mosi:02X}/R:{self.miso:02X}"


def decode_i2c(scl: np.ndarray, sda: np.ndarray) -> List[I2CEvent]:
    """Decode I2C transactions from boolean/0-1 SCL and SDA sample arrays."""
    n = min(scl.size, sda.size)
    if n < 4:
        return []

    events: List[I2CEvent] = []
    in_tx = False
    expect_addr = False
    bit_count = 0
    cur_byte = 0
    byte_start = 0

    prev_scl = int(scl[0])
    prev_sda = int(sda[0])

    for i in range(1, n):
        c_scl = int(scl[i])
        c_sda = int(sda[i])

        # START / Repeated START: SDA falling while SCL high
        if prev_scl == 1 and c_scl == 1 and prev_sda == 1 and c_sda == 0:
            events.append(I2CEvent(kind="START", start_idx=i, end_idx=i, label="S"))
            in_tx = True
            expect_addr = True
            bit_count = 0
            cur_byte = 0
            byte_start = i

        # STOP: SDA rising while SCL high
        elif prev_scl == 1 and c_scl == 1 and prev_sda == 0 and c_sda == 1:
            if in_tx:
                events.append(I2CEvent(kind="STOP", start_idx=i, end_idx=i, label="P"))
            in_tx = False
            expect_addr = False
            bit_count = 0

        # Data / ACK sampled on SCL rising edge
        elif in_tx and prev_scl == 0 and c_scl == 1:
            if bit_count == 0:
                byte_start = i
                cur_byte = c_sda
                bit_count = 1
            elif bit_count < 8:
                cur_byte = (cur_byte << 1) | c_sda
                bit_count += 1
            else:
                # 9th clock = ACK (SDA=0) or NACK (SDA=1)
                ack = c_sda == 0
                ack_str = "ACK" if ack else "NACK"
                if expect_addr:
                    addr7 = cur_byte >> 1
                    rw = "R" if (cur_byte & 1) else "W"
                    events.append(
                        I2CEvent(
                            kind="ADDR",
                            start_idx=byte_start,
                            end_idx=i,
                            label=f"0x{addr7:02X} {rw} {ack_str}",
                            value=cur_byte,
                            ack=ack,
                        )
                    )
                    expect_addr = False
                else:
                    events.append(
                        I2CEvent(
                            kind="DATA",
                            start_idx=byte_start,
                            end_idx=i,
                            label=f"0x{cur_byte:02X} {ack_str}",
                            value=cur_byte,
                            ack=ack,
                        )
                    )
                bit_count = 0
                cur_byte = 0

        prev_scl = c_scl
        prev_sda = c_sda

    return events


def decode_uart(rx: np.ndarray, sample_rate_hz: int, baudrate: int = 115200) -> List[UARTByte]:
    """Decode standard 8N1 UART frames from a 0/1 logic sample array."""
    n = rx.size
    spb = float(sample_rate_hz) / float(baudrate)
    if n < 12 or spb < 2.0:
        return []

    out: List[UARTByte] = []
    i = 1
    while i < n:
        # Look for idle-high -> start-bit-low falling edge
        if int(rx[i - 1]) == 1 and int(rx[i]) == 0:
            stop_center = int(round(i + 9.5 * spb))
            if stop_center >= n:
                break

            # Confirm start bit is still low near its midpoint
            start_mid = int(round(i + 0.5 * spb))
            if int(rx[start_mid]) != 0:
                i += 1
                continue

            val = 0
            for bit in range(8):
                pos = int(round(i + (1.5 + bit) * spb))
                if int(rx[pos]) != 0:
                    val |= 1 << bit

            framing_ok = int(rx[stop_center]) == 1
            end_idx = min(n - 1, int(round(i + 10.0 * spb)))
            out.append(UARTByte(start_idx=i, end_idx=end_idx, value=val, framing_ok=framing_ok))
            # Advance to middle of stop bit so next start edge is caught immediately
            i = stop_center + 1
        else:
            i += 1

    return out


def format_i2c_summary(events: List[I2CEvent]) -> str:
    if not events:
        return "I2C: (no transitions)"
    return "I2C: " + " -> ".join(e.label for e in events[:16])


def format_uart_summary(items: List[UARTByte]) -> str:
    if not items:
        return "UART: (no bytes)"
    ascii_chars = "".join(chr(b.value) if 32 <= b.value <= 126 else "." for b in items)
    hex_str = " ".join(f"{b.value:02X}" for b in items[:16])
    return f'UART: "{ascii_chars}"  [{hex_str}]'


def decode_spi(
    cs: np.ndarray,
    sck: np.ndarray,
    miso: np.ndarray,
    mosi: np.ndarray,
) -> List[SPIByte]:
    """Decode SPI Mode 0 (CPOL=0, CPHA=0, MSB-first, active-low CS) bytes."""
    n = min(cs.size, sck.size, miso.size, mosi.size)
    if n < 8:
        return []

    out: List[SPIByte] = []
    bit_cnt = 0
    cur_mosi = 0
    cur_miso = 0
    byte_start = 0

    prev_sck = int(sck[0])
    for i in range(1, n):
        c_cs = int(cs[i])
        c_sck = int(sck[i])

        if c_cs != 0:
            # CS inactive high resets bit alignment
            bit_cnt = 0
            cur_mosi = 0
            cur_miso = 0
        elif prev_sck == 0 and c_sck == 1:
            # Rising edge of SCK samples both MOSI & MISO (MSB first)
            if bit_cnt == 0:
                byte_start = i
            cur_mosi = (cur_mosi << 1) | int(mosi[i])
            cur_miso = (cur_miso << 1) | int(miso[i])
            bit_cnt += 1
            if bit_cnt == 8:
                out.append(SPIByte(start_idx=byte_start, end_idx=i, mosi=cur_mosi, miso=cur_miso))
                bit_cnt = 0
                cur_mosi = 0
                cur_miso = 0

        prev_sck = c_sck

    return out


def format_spi_summary(items: List[SPIByte]) -> str:
    if not items:
        return "SPI: (no bytes)"
    mosi_hex = " ".join(f"{b.mosi:02X}" for b in items[:8])
    miso_hex = " ".join(f"{b.miso:02X}" for b in items[:8])
    extra = ""
    if len(items) >= 4 and items[0].mosi == 0x9F:
        jedec = (items[1].miso << 16) | (items[2].miso << 8) | items[3].miso
        if jedec == 0xEF4017:
            extra = " (Winbond W25Q64!)"
        elif jedec != 0xFFFFFF and jedec != 0x000000:
            extra = f" (JEDEC=0x{jedec:06X})"
    return f"SPI: TX[{mosi_hex}] RX[{miso_hex}]{extra}"
