# Binary Frame Protocol (v2.0)

Used between the STM32F103C8T6 firmware and the Python host over either **zero-copy DMA `USART1`** (`921600 bps` default over CH340; `1500000` / `2000000` / `460800` / `115200 bps` selectable in host UI) or **auto-routed Full-Speed USB 2.0 CDC-ACM** (`VID 0x1209 / PID 0x0001`). Backward-compatible with v0.1 / v0.2 / v1.0.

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

Voltage conversion on host (using live `VDDA_MV` from `InfoFrame`, falling back to `3.30 V`):

$$V = \frac{\text{raw}}{4095} \times \frac{\text{VDDA\_MV}}{1000}\text{ V}$$

## 2.5. MCU → PC: 8-Channel Logic Analyzer Frame

Uses the exact same header layout as the Analog Waveform Frame, distinguished by `TYPE = 0x02`:

| Offset | Size (bytes) | Field | Description |
|---|---|---|---|
| 0 | 2 | `SOF` | Fixed magic `0xAA 0x55` |
| 2 | 1 | `TYPE` | `0x02` = 8-channel logic capture block |
| 3 | 1 | `SEQ` | Wrapping sequence counter (`0..255`) |
| 4 | 4 | `SAMPLE_RATE_HZ` | Actual TIM2 DMA sampling rate in Hz (`uint32`, up to `1,000,000`) |
| 8 | 2 | `COUNT` | Number of byte samples `N` (`1..2048`, `uint16`) |
| 10 | `N` | `SAMPLES` | Packed 8-bit port snapshots (`uint8[N]`; bit `0..7` = `CH0(PB8)..CH7(PB15)`) |
| `10 + N` | 2 | `CRC16` | CRC-16/CCITT-FALSE over bytes `[2 .. 10 + N - 1]` |

Default channel assignments on STM32F103C8T6:
- `CH0 (PB8)`: I2C `SCL` (0.96" SSD1306 OLED)
- `CH1 (PB9)`: I2C `SDA` (0.96" SSD1306 OLED)
- `CH2 (PB10)`: Hardware `USART3` TX (`115200 bps` 8N1 `"STM32"` in Demo mode)
- `CH3 (PB11)`: General-purpose 3.3 V logic input
- `CH4 (PB12)`: Hardware `SPI2` `CS` (W25Q64 Flash)
- `CH5 (PB13)`: Hardware `SPI2` `SCK`
- `CH6 (PB14)`: Hardware `SPI2` `MISO` (`D0`)
- `CH7 (PB15)`: Hardware `SPI2` `MOSI` (`D1`)

## 2.6. MCU → PC: Device Info / Calibration Frame

Sent in response to `CMD_GET_INFO (0x06)` using the same framing (`TYPE = 0x80`, `COUNT = 12` bytes payload):

| Payload Offset | Size | Field | Description |
|---|---|---|---|
| 0..2 | 3 | `VER_MAJOR/MINOR/PATCH` | Firmware semantic version (`uint8[3]`, e.g. `2.0.0`) |
| 3 | 1 | `CAPS` | Bitmask: `bit0=HW_TRIG`, `bit1=PRE_TRIG`, `bit2=VREFINT`, `bit3=TX_DMA`, `bit4=OLED` |
| 4 | 2 | `VDDA_MV` | Measured analog supply rail in mV via internal `VREFINT (1.20 V)` (`uint16`) |
| 6 | 2 | `FREE_HEAP` | Current FreeRTOS free heap bytes (`uint16`) |
| 8 | 1 | `TRIG_MODE` | `0=OFF`, `1=AUTO`, `2=NORMAL` |
| 9 | 1 | `TRIG_EDGE` | `0=RISING`, `1=FALLING` |
| 10 | 2 | `TRIG_LEVEL_RAW` | 12-bit hardware trigger threshold (`0..4095`, `uint16`) |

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
| `0x05` | `SET_MODE` | `uint8` | `0x00` = Oscilloscope (ADC), `0x01` = Logic Analyzer (8-CH passive), `0x02` = Logic Analyzer + 3-Bus (`I2C + UART + SPI W25Q64`) demo burst |
| `0x06` | `GET_INFO` | none | Reply with `TYPE=0x80` device info + `VREFINT`-calibrated `VDDA_MV` |
| `0x07` | `SET_TRIGGER` | `u8 mode, u8 edge, u16 level` (4 B) | Configure on-chip hardware trigger (`mode`: `0=OFF`, `1=AUTO`, `2=NORMAL`; `edge`: `0=RISING`, `1=FALLING`) |
