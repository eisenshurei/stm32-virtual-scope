# STM32 Virtual Scope & Logic Analyzer

A portable, dual-mode PC virtual instrument (**12-bit Oscilloscope + 8-Channel Logic Analyzer with I2C/UART Protocol Decoders**) built on **STM32F103C8T6** (SPL + `arm-none-eabi-gcc`) and **Python (PyQt6 + PyQtGraph)**.

| Oscilloscope Mode (1 kHz Square Wave + FFT) | 8-CH Logic Analyzer Mode (Live OLED I2C ACK + UART Decode) |
|---|---|
| ![Oscilloscope 1 kHz Square & FFT](docs/screenshots/square_1khz_fft.png) | ![8-CH Logic Analyzer I2C & UART Decode](docs/screenshots/logic_i2c_uart_decode.png) |

## Highlights (v0.2.0)

- **Dual-Mode Hardware Capture (Zero Extra RAM)**:
  - **Oscilloscope Mode**: `TIM2_CC2` hardware-triggers `ADC1 (PA0, 12-bit)` → `DMA1_Ch1` (`1024` samples, `10 kSps – 500 kSps`), with built-in `TIM3_CH1 (PA6)` `1 kHz` self-test PWM.
  - **8-Channel Logic Analyzer Mode**: `TIM2_UP` hardware-triggers `DMA1_Ch2` to sample `GPIOB->IDR[15:8]` (`PB8–PB15`, `2048` byte snapshots, `100 kSps – 1 MSps`) into a shared 2 KB capture union.
- **Live Protocol Decoders & On-Board 0.96" OLED**:
  - Real-time **I2C decoder** (`START`, 7-bit `Addr + R/W`, `DATA`, `ACK/NACK`, `STOP`) verified on a real **0.96" SSD1306 OLED** connected to `PB8 (SCL) / PB9 (SDA)` — displaying live instrument status on the OLED while decoding every real hardware `ACK` on PC.
  - Real-time **UART 8N1 decoder** verified on hardware `USART3 (PB10 @ 115200 bps)` decoding `"STM32"`.
- **High-Speed Binary Link (`921600 bps`)**: Little-endian framing with **CRC-16/CCITT-FALSE** and sequence tracking ([docs/protocol.md](docs/protocol.md)) — **30.4 FPS** (Oscilloscope) / **34.3 FPS** (Logic Analyzer), **0 CRC errors, 0 dropped frames**.
- **Interactive Python Host**: Mode switching (`Oscilloscope` ↔ `8-CH Logic`), USB-UART COM auto-prioritization, software edge trigger, auto measurements (`Freq / Vpp / Vmax / Vmin / Vavg`), Hann-window FFT, zoomable decoded protocol bubbles, one-click PNG export, and hardware-free **Mock Generator** for both modes.

## System Architecture

```mermaid
flowchart LR
  subgraph MCU["STM32F103C8T6 (72 MHz, SPL + GCC, 7.7 KB Flash / 3.7 KB RAM)"]
    PWM["TIM3_CH1 (PA6)\n1 kHz Self-Test PWM"] -. "Optional jumper" .-> ADC
    TIM2["TIM2\nCC2 (ADC) / UP (Logic)"] --> ADC["ADC1 (PA0)\n12-bit → DMA1_Ch1"]
    TIM2 --> LOGIC["GPIOB IDR[15:8]\nPB8..PB15 → DMA1_Ch2"]
    OLED["0.96&quot; SSD1306 OLED\nPB8(SCL) / PB9(SDA)"] <--> LOGIC
    U3["USART3 TX (PB10)\n115200 Demo Burst"] --> LOGIC
    ADC --> BUF["Shared 2 KB Union Buffer\n+ Binary Frame / CRC-16"]
    LOGIC --> BUF
    BUF --> UART["USART1 (PA9/PA10)\n921600 bps + RX RingBuf"]
    UART --> CMD["Command Parser\n(Mode / Rate / Single / Run / Stop)"] --> TIM2
  end

  UART <== "CH340 USB-UART" ==> HOST["Python Host (PyQt6 + PyQtGraph)\nTrigger · FFT · I2C/UART Decoders · Mock Mode"]
```

## Benchmarked Hardware Performance (v0.2.0)

| Metric | Measured Result | Notes |
|---|---|---|
| MCU Footprint | **7,732 B Flash (11.80%)** / **3,704 B RAM (18.09%)** | Includes Oscilloscope + Logic Analyzer + OLED Driver + 5×7 Font |
| Oscilloscope Sample Rate | **10 kSps – 500 kSps** | Remote-configurable via `SET_SAMPLE_RATE` |
| Logic Analyzer Sample Rate | **100 kSps – 1 MSps** (8 channels) | `TIM2_UP → DMA1_Ch2` reading `GPIOB->IDR[15:8]` |
| Sustained UART Throughput (`921600 bps`) | **30.4 FPS** (Osc) / **34.3 FPS** (Logic) | `2060 B/frame`, `0` CRC errors, `Drop: 0` |
| Frequency Accuracy (`1 kHz` self-test) | **1000.00 Hz** (`0.00%` error), **3.300 Vpp** | Verified at `100 kSps` and `50 kSps` |
| Live Protocol Decoding | `I2C: S -> 0x3C W ACK -> 0x00 ACK -> 0x81 ACK -> 0xCF ACK -> P` | Verified on real SSD1306 OLED + `UART: "STM32"` on `PB10` |

### Real Analog Sensor Test (Photoresistor `AO -> PA0`)

| Shaded (`Vavg = 2.438 V`) | Illuminated (`Vavg = 0.450 V`) |
|---|---|
| ![Photoresistor Shaded](docs/screenshots/photoresistor_dark.png) | ![Photoresistor Illuminated](docs/screenshots/photoresistor_bright.png) |

## Hardware Wiring

> **Safety Notice**: STM32F103 ADC & GPIO pins operate at **0–3.3 V**. Always unplug USB before modifying wires, leave `CH340 VCC` disconnected when powering from ST-Link, and verify `VDD`/`GND` polarity on your OLED module before power-up.

| Group | STM32F103C8T6 | External Module | Notes |
|---|---|---|---|
| Power + SWD | `3V3`, `GND`, `SWDIO`, `SWCLK` | **ST-Link V2** (`3.3V`, `GND`, `SWDIO`, `SWCLK`) | Single 3.3 V supply (`BOOT0=0`, `BOOT1=0`) |
| UART Link | `PA9 (TX)`, `PA10 (RX)`, `GND` | **CH340** (`RXD`, `TXD`, `GND`) | Cross-connect TX/RX; CH340 jumper on `3.3V`; `VCC` unconnected |
| Oscilloscope Self-Test | `PA0 (ADC1_IN0)` | `PA6 (TIM3_CH1)` | Optional single jumper for `1 kHz` square-wave self-test |
| 0.96" I2C OLED (Optional) | `3.3V`, `GND`, `PB8`, `PB9` | **SSD1306 OLED** (`VDD`, `GND`, `SCK/SCL`, `SDA`) | Auto-detected at boot; sampled directly by Logic CH0/CH1 |
| Logic Channels CH2–CH7 | `PB10`–`PB15` | User signals (`0–3.3 V`) | `PB10` outputs `USART3` `"STM32"` in Demo mode |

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
- [ ] **v1.0.0**: FreeRTOS task architecture (Capture / TX / Command / OLED tasks), optional USB CDC link, full engineering notes & demo video.

## Repository Structure

```text
.
├── firmware/   # STM32F103C8T6 firmware (SPL V3.6.0 + arm-none-eabi-gcc + Makefile)
├── host/       # Python host app (PyQt6 + PyQtGraph + pyserial + numpy) & unit tests
└── docs/       # Binary protocol v0.2 specification & live hardware screenshots
```

## License

MIT License — see [LICENSE](LICENSE).
