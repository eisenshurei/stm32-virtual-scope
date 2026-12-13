# Binary Frame Protocol (v0.1)

Used between the STM32F103C8T6 firmware and the Python host over UART (`921600 bps` default; `115200 bps` also supported for bring-up; upgradable to USB CDC without changing the framing).

All multi-byte integers are **little-endian**.

## 1. Checksum: CRC-16/CCITT-FALSE

- Polynomial: `0x1021`
- Initial value: `0xFFFF`
- Input/Output reflection: None
- Final XOR: `0x0000`
- Check over `b"123456789"`: `0x29B1`

## 2. MCU → PC: Analog Waveform Frame

| Offset | Size (bytes) | Field | Description |
|---|---|---|---|
| 0 | 2 | `SOF` | Fixed magic `0xAA 0x55` |
| 2 | 1 | `TYPE` | `0x01` = 12-bit ADC waveform block |
| 3 | 1 | `SEQ` | Wrapping sequence counter (`0..255`) for packet-loss detection |
| 4 | 4 | `SAMPLE_RATE_HZ` | Actual ADC trigger rate in Hz (`uint32`) |
| 8 | 2 | `COUNT` | Number of samples `N` (`1..4096`, `uint16`) |
| 10 | `2 * N` | `SAMPLES` | Raw 12-bit ADC values (`0..4095`, `uint16[N]`) |
| `10 + 2 * N` | 2 | `CRC16` | CRC-16/CCITT-FALSE over bytes `[2 .. 10 + 2*N - 1]` |

Voltage conversion on host:

$$V = \frac{\text{raw}}{4095} \times 3.3\text{ V}$$

## 3. PC → MCU: Control Command Frame

| Offset | Size (bytes) | Field | Description |
|---|---|---|---|
| 0 | 2 | `SOF` | Fixed magic `0x55 0xAA` |
| 2 | 1 | `CMD` | Command ID (see table below) |
| 3 | 1 | `LEN` | Payload length in bytes (`0..16`) |
| 4 | `LEN` | `ARG` | Command payload |
| `4 + LEN` | 2 | `CRC16` | CRC-16/CCITT-FALSE over bytes `[2 .. 4 + LEN - 1]` |

### Command IDs

| `CMD` | Name | `ARG` | Behavior |
|---|---|---|---|
| `0x01` | `SET_SAMPLE_RATE` | `uint32` (Hz) | Update TIM trigger rate |
| `0x02` | `SINGLE_CAPTURE` | none | Capture one block and transmit |
| `0x03` | `START_CONTINUOUS` | none | Continuously capture and transmit blocks |
| `0x04` | `STOP` | none | Stop active capture |
