# STM32 Virtual Scope & Logic Analyzer

[![CI](https://github.com/shirleychan0428/stm32-virtual-scope/actions/workflows/ci.yml/badge.svg)](https://github.com/shirleychan0428/stm32-virtual-scope/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/shirleychan0428/stm32-virtual-scope)](https://github.com/shirleychan0428/stm32-virtual-scope/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A portable, dual-mode PC virtual instrument (**12-bit Oscilloscope with Hardware 25% Pre-Trigger + 8-Channel Logic Analyzer with Simultaneous I2C / UART / SPI Decoders**) built on **STM32F103C8T6 (FreeRTOS V11.1.0 + SPL + `arm-none-eabi-gcc`)** and **Python (PyQt6 + PyQtGraph)**.

| Oscilloscope Mode (1 kHz Square Wave + FFT) | 8-CH Logic Analyzer Mode (Simultaneous I2C + UART + SPI W25Q64) |
|---|---|
| ![Oscilloscope 1 kHz Square & FFT](docs/screenshots/square_1khz_fft.png) | ![8-CH Logic Analyzer 3-Bus I2C UART SPI Decode](docs/screenshots/logic_3bus_i2c_uart_spi.png) |

## Highlights (v2.0.0)

- **FreeRTOS V11.1.0 Zero-Copy Multi-Task Firmware**:
  - `CmdTask` (prio 3): Woken directly by `USART1` / USB RX ISR via `vTaskNotifyGiveFromISR` for low-latency binary command handling (`SET_MODE`, `SET_SAMPLE_RATE`, `SET_TRIGGER`, `GET_INFO`).
  - `CaptureTxTask` (prio 2): Runs `TIM2_CC2 -> ADC1 + DMA1_Ch1` (Oscilloscope, `10–500 kSps`) or `TIM2_UP -> GPIOB->IDR[15:8] + DMA1_Ch2` (8-CH Logic, `100 kSps–1 MSps`), suspending on DMA TC semaphores (`g_dma_done_sem` & zero-copy `USART1 TX DMA1_Ch4` `g_tx_done_sem`) with zero busy-waiting, while protecting `PB8/PB9` via `g_i2c_bus_mutex`.
  - `OledTask` (prio 1): Receives state snapshots via `xQueueOverwrite` to display live mode, sample rate, real `VDDA` voltage, active link (`URT`/`USB`), and FreeRTOS free heap on the 0.96" OLED.
- **On-Chip Hardware Trigger & Exact 25% Pre-Trigger**:
  - Circular DMA + two-stage arming (`ADC_AnalogWatchdog` in Oscilloscope mode; `EXTI8` in Logic mode) + `TIM4` one-shot post-trigger stop captures **25% pre-trigger + 75% post-trigger** with **0-sample edge jitter** (`index 255 -> 256` on hardware), supporting `OFF` / `AUTO` / `NORMAL` modes and rising/falling edges.
- **Internal `VREFINT` Real `VDDA` Self-Calibration**:
  - Samples STM32's factory-calibrated `1.20 V` internal reference (`ADC1_IN17`) at boot and reports true `VDDA` (measured `3276–3280 mV` on hardware) to the host via `GET_INFO (0x06)` so voltage scaling compensates for USB rail droop automatically.
- **Simultaneous 3-Bus Live Hardware Protocol Decoding (`I2C + UART + SPI`)**:
  - **I2C (`PB8/PB9`)**: Real 0.96" SSD1306 OLED transactions (`START`, 7-bit `Addr + R/W`, `ACK/NACK`, `DATA`, `STOP`).
  - **UART (`PB10`)**: Hardware `USART3` 8N1 @ `115200 bps` decoding `"STM32"`.
  - **SPI Mode 0 (`PB12–PB15`)**: Hardware `SPI2` reading JEDEC ID (`0x9F`) from a real **Winbond W25Q64** Flash (`0xEF 0x40 0x17`).
- **Dual-Link Transport (`USART1 DMA` + Bare-Metal USB 2.0 CDC-ACM)**:
  - Rock-solid `921600 bps` binary UART with CRC-16/CCITT-FALSE (`0` drops / `0` CRC errors in 10 s soak tests) plus an integrated bare-metal Full-Speed USB CDC-ACM stack (`firmware/src/usb_cdc.c`, `VID 0x1209 / PID 0x0001`) that auto-activates on boards with a `1.5 kΩ` `PA12 (D+)` pull-up and data USB cable.
- **Feature-Rich PyQt6 + PyQtGraph Host & GitHub Actions CI**:
  - Interactive movable measurement cursors (`Δt / 1/Δt / ΔV`), one-click **CSV waveform export** (`host/scope/exporter.py`) & PNG capture, `Fit Active` auto-zoom, Hann-window FFT, COM auto-prioritization, hardware-free **Mock Generator**, and automated CI builds (`arm-none-eabi-gcc` + Python unit tests).

## System Architecture

```mermaid
flowchart LR
  subgraph MCU["STM32F103C8T6 (72 MHz · FreeRTOS V11.1.0 · 24.7 KB Flash / 14.5 KB RAM)"]
    ISR_RX["USART1 / USB RX ISR\n(Prio 6)"] -- "vTaskNotifyGiveFromISR" --> T_CMD["CmdTask (Prio 3)\nBinary Command Parser"]
    T_CMD -- "xQueueOverwrite" --> T_OLED["OledTask (Prio 1)\nMode · VDDA · Heap"]
    T_CMD -- "Config + Notify" --> T_CAP["CaptureTxTask (Prio 2)\nCircular DMA + 25% Pre-Trigger"]
    ISR_TRIG["AWD / EXTI8 + TIM4\nDMA1 Ch1/Ch2/Ch4 TC"] -- "xSemaphoreGiveFromISR" --> T_CAP
    T_CAP <--> MTX["g_i2c_bus_mutex"] <--> T_OLED
    MTX <--> OLED["0.96&quot; SSD1306 OLED\nPB8(SCL) / PB9(SDA)"]
    PWM["TIM3_CH1 (PA6)\n1 kHz Self-Test"] -.-> T_CAP
    U3["USART3 (PB10)\n115200 &quot;STM32&quot;"] -.-> T_CAP
    S2["SPI2 (PB12-PB15)\nW25Q64 JEDEC 0x9F"] -.-> T_CAP
  end

  T_CAP <== "921600 bps DMA UART (CH340)\nor Auto-Routed USB CDC" ==> HOST["Python Host (PyQt6 + PyQtGraph)\nCursors · CSV · FFT · I2C/UART/SPI Decoders"]
```

## Benchmarked Hardware Performance (v2.0.0)

| Metric | Measured Result | Notes |
|---|---|---|
| MCU Footprint | **24,708 B Flash (37.70%)** / **14,488 B RAM (70.74%)** | FreeRTOS V11.1.0 (8 KB `heap_4`) + Pre-Trigger + SPI2 + USB CDC + OLED |
| Oscilloscope Sample Rate | **10 kSps – 500 kSps** | Circular `ADC1 + DMA1_Ch1` with `AWD + TIM4` 25% pre-trigger |
| Logic Analyzer Sample Rate | **100 kSps – 1 MSps** (8 channels) | `TIM2_UP → DMA1_Ch2` reading `GPIOB->IDR[15:8]` |
| Hardware Pre-Trigger Accuracy | **Exact `index 255 → 256` (`0`-sample jitter)** | Verified 8/8 rising & 5/5 falling edges; `NORMAL` mode `0` false triggers |
| `VREFINT` Supply Calibration | **`VDDA = 3276–3280 mV`** (live via `ADC1_IN17`) | Auto-synced to host via `GET_INFO (0x06)` |
| 10 s Soak Test (`921600 bps` DMA TX) | **25.99 FPS** (Osc, 142 f) / **28.90 FPS** (3-Bus Logic, 147 f) | **`0` CRC errors, `Drop: 0`**, `1000.00 Hz` (`0.00%` freq jitter) |
| Live 3-Bus Protocol Decoding (`500 kSps`) | `I2C: 0x3C W ACK` · `UART: "STM32"` · `SPI: W25Q64 (0xEF4017)` | All 3 real hardware buses decoded in a single capture frame |

### UART Baud-Rate Stress Test (CH340 + DuPont Wires)

| Baud Rate | STM32 BRR Error | Measured Throughput | Link Reliability |
|---|---|---|---|
| **`921,600 bps` (Default)** | `0.16%` | **26.0 FPS (Osc) / 28.9 FPS (Logic)** | **`0` CRC errors, `0` drops (289/289 frames)** |
| `1,500,000 bps` | `0.00%` | 32.8–38.1 FPS | ~0.6% CRC error rate; occasional command byte corruption |
| `2,000,000 bps` | `0.00%` | 24.1–24.4 FPS (effective) | ~35% CRC error rate (CH340 RX FIFO / DuPont limit; CRC-16 rejects all bad frames) |

> **Note on Budget Type-C BluePill Clones**: Some entry-level Type-C STM32F103C8T6 boards omit the `5.1 kΩ` `CC1/CC2` Rd pull-down resistors (so USB-C-to-C cables supply no power) and/or a proper `1.5 kΩ` `PA12 (D+)` pull-up resistor. The firmware includes bare-metal Full-Speed USB CDC-ACM (`usb_cdc.c`) for compliant boards while defaulting cleanly to `921600 bps` DMA UART over CH340.

### Real Analog Sensor Test (Photoresistor `AO -> PA0`)

| Shaded (`Vavg = 2.438 V`) | Illuminated (`Vavg = 0.450 V`) |
|---|---|
| ![Photoresistor Shaded](docs/screenshots/photoresistor_dark.png) | ![Photoresistor Illuminated](docs/screenshots/photoresistor_bright.png) |

## Hardware Wiring

> **Safety Notice**: STM32F103 ADC & GPIO pins operate at **0–3.3 V**. Always unplug all USB cables before modifying wires (never power simultaneously from ST-Link and Type-C/CH340), leave `CH340 VCC` disconnected when powering from ST-Link, and verify `VDD`/`GND` polarity before power-up.

| Group | STM32F103C8T6 | External Module | Notes |
|---|---|---|---|
| Power + SWD | `3V3`, `GND`, `SWDIO`, `SWCLK` | **ST-Link V2** (`3.3V`, `GND`, `SWDIO`, `SWCLK`) | Single 3.3 V supply (`BOOT0=0`, `BOOT1=0`) |
| UART Link | `PA9 (TX)`, `PA10 (RX)`, `GND` | **CH340** (`RXD`, `TXD`, `GND`) | Cross-connect TX/RX; CH340 jumper on `3.3V`; `VCC` unconnected |
| Oscilloscope Self-Test | `PA0 (ADC1_IN0)` | `PA6 (TIM3_CH1)` | Optional single jumper for `1 kHz` square-wave self-test |
| 0.96" I2C OLED (`CH0–CH1`) | `3.3V`, `GND`, `PB8`, `PB9` | **SSD1306 OLED** (`VDD`, `GND`, `SCK/SCL`, `SDA`) | Auto-detected at boot; captured on Logic CH0/CH1 |
| UART Self-Test (`CH2`) | `PB10` | *(Internal `USART3` TX)* | Outputs `"STM32"` @ `115200` 8N1 in 3-Bus Demo mode |
| W25Q64 SPI Flash (`CH4–CH7`) | `3.3V`, `GND`, `PB12`, `PB13`, `PB14`, `PB15` | **W25Q64** (`VCC`, `GND`, `CS`, `SLK`, `D0/MISO`, `D1/MOSI`) | Optional; hardware `SPI2` reads JEDEC ID `0xEF4017` |

## Quick Start

### 1. Build & Flash Firmware

Requires `arm-none-eabi-gcc`, GNU `make`, and `pyocd` (or flash the prebuilt `stm32-virtual-scope.hex` from [Releases](https://github.com/shirleychan0428/stm32-virtual-scope/releases)).

```bash
cd firmware
make          # builds build/stm32-virtual-scope.{elf,hex,bin} (0 warnings)
make flash    # flashes via ST-Link V2 using pyOCD
```

### 2. Run the Python Host

Works on Windows/Linux/macOS (Python 3.10+). Try **Mock Generator** immediately with no hardware connected.

```bash
cd host
python -m venv .venv
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
# Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python app.py
```

### 3. Run Unit Tests

```bash
cd host
python -m unittest discover -s tests -v
```

## Roadmap

- [x] **v0.1.0**: TIM2-triggered ADC1 + DMA capture, 921600 bps CRC-16 binary protocol, PyQtGraph real-time viewer, edge trigger, auto measurements, FFT spectrum, mock mode.
- [x] **v0.2.0**: 8-channel TIM2+DMA logic analyzer (`PB8–PB15`, up to 1 MSps), live I2C & UART protocol decoders, on-board 0.96" SSD1306 OLED status readout, dual-mode host UI.
- [x] **v1.0.0**: FreeRTOS V11.1.0 multi-task architecture (`CmdTask` / `CaptureTxTask` / `OledTask`, DMA TC binary semaphores, I2C bus mutex, live heap readout on OLED, stack-overflow hooks).
- [x] **v2.0.0**: GitHub Actions CI, zero-copy `USART1` TX DMA (`DMA1_Ch4`), circular DMA + `AWD`/`EXTI8` + `TIM4` **25% hardware pre-trigger** (`OFF`/`AUTO`/`NORMAL`), internal `VREFINT` real `VDDA` calibration, hardware `SPI2` **W25Q64** 3-bus decoder (`I2C + UART + SPI`), bare-metal Full-Speed USB CDC-ACM dual-link, movable measurement cursors (`Δt/1/Δt/ΔV`), and CSV export.

## Repository Structure

```text
.
├── .github/workflows/  # GitHub Actions CI (ARM GCC firmware build + Python unit tests)
├── firmware/           # STM32F103C8T6 firmware (FreeRTOS V11.1.0 + SPL V3.6.0 + Makefile)
├── host/               # Python host app (PyQt6 + PyQtGraph + pyserial + numpy) & unit tests
└── docs/               # Binary protocol v2.0 specification & live hardware screenshots
```

## License

MIT License — see [LICENSE](LICENSE).
