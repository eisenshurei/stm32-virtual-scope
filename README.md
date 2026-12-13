# STM32 Virtual Scope

A portable PC-based virtual instrument (**oscilloscope + upcoming logic analyzer**) built on **STM32F103C8T6** (SPL + `arm-none-eabi-gcc`) and **Python (PyQt6 + PyQtGraph)**.

![Live 1 kHz Square Wave & Odd-Harmonic FFT Spectrum captured on STM32F103C8T6](docs/screenshots/square_1khz_fft.png)

## Highlights (v0.1.0)

- **Zero-jitter hardware-timed sampling**: `TIM2_CC2` triggers `ADC1 (PA0, 12-bit)` directly into `DMA1_Channel1` (`1024` samples/block, `10 kSps – 500 kSps` dynamically configurable from PC).
- **High-speed binary UART link (`921600 bps`)**: Custom little-endian frame protocol with **CRC-16/CCITT-FALSE** and sequence tracking ([docs/protocol.md](docs/protocol.md)) — benchmarked at **30.4 FPS** with **0 CRC errors / 0 dropped frames** over CH340.
- **Built-in self-test generator**: `TIM3_CH1 (PA6)` outputs a `1 kHz` 50% duty square wave (`0–3.3 V`) so anyone can verify the oscilloscope with a single jumper wire (`PA6 -> PA0`) and no external signal generator.
- **Interactive Python host**: Real-time time-domain waveform, rising/falling software edge trigger, auto measurements (`Freq`, `Vpp`, `Vmax`, `Vmin`, `Vavg`), Hann-windowed FFT spectrum, one-click PNG export, plus a built-in **Mock Generator** mode for testing without hardware.

## System Architecture

```mermaid
flowchart LR
  subgraph MCU["STM32F103C8T6 (72 MHz, SPL + GCC)"]
    PWM["TIM3_CH1 (PA6)\n1 kHz Self-Test PWM"] -. "Optional jumper\n(0–3.3 V)" .-> ADC
    TIM2["TIM2_CC2\n10k–500k Hz Trigger"] --> ADC["ADC1 (PA0)\n12-bit, 12 MHz ADCCLK"]
    ADC --> DMA["DMA1_Ch1\n1024-sample Block"]
    DMA --> PROTO["Binary Framing\n+ CRC-16/CCITT"]
    PROTO --> UART["USART1 (PA9/PA10)\n921600 bps + RX RingBuf"]
    UART --> CMD["Command Parser\n(Rate / Single / Run / Stop)"] --> TIM2
  end

  UART <== "CH340 USB-UART" ==> HOST["Python Host (PyQt6 + PyQtGraph)\nStreaming Parser · Trigger · FFT · Measurements"]
```

## Benchmarked Performance (v0.1.0 Hardware)

| Metric | Measured Result | Notes |
|---|---|---|
| MCU Resources | **5,168 B Flash (7.89%)** / **3,696 B RAM (18.05%)** | STM32F103C8T6 (64 KB Flash / 20 KB SRAM) |
| Sample Rate Range | **10 kSps – 500 kSps** | Remote-configurable via `SET_SAMPLE_RATE` command |
| UART Throughput (`921600 bps`) | **30.41 FPS** (`63` frames / `2.07 s`) | 1024 samples/frame (`2060 B`), 0 CRC errors, 0 drops |
| Frequency Accuracy (`1 kHz` test) | **1000.00 Hz** (`0.00%` error) | Verified at both `100 kSps` and `50 kSps` |
| Voltage Accuracy | **3.300 Vpp** (`0.000 V – 3.300 V`) | 12-bit ADC (`Vref = 3.3 V`) |

### Real Sensor Test (Photoresistor Analog Output)

Connecting a `3.3 V`-powered photoresistor module (`AO -> PA0`) shows real-time ambient light response (`2.438 V` shaded vs. `0.450 V` bright):

| Shaded (`Vavg = 2.438 V`) | Illuminated (`Vavg = 0.450 V`) |
|---|---|
| ![Photoresistor Shaded](docs/screenshots/photoresistor_dark.png) | ![Photoresistor Illuminated](docs/screenshots/photoresistor_bright.png) |

## Hardware Wiring

> **Safety Notice**: STM32F103 ADC pins tolerate **0–3.3 V only**. Always unplug USB before changing wires, keep `CH340 VCC` disconnected when powering from ST-Link, and never apply >3.3 V or negative voltages to `PA0`.

| Signal | STM32F103C8T6 | External Module | Notes |
|---|---|---|---|
| Power + SWD | `3V3`, `GND`, `SWDIO`, `SWCLK` | **ST-Link V2** (`3.3V`, `GND`, `SWDIO`, `SWCLK`) | Single power source (`BOOT0=0`, `BOOT1=0`) |
| UART TX/RX | `PA9 (TX)`, `PA10 (RX)`, `GND` | **CH340** (`RXD`, `TXD`, `GND`) | Cross-connect TX/RX; leave `CH340 VCC` unconnected; set CH340 jumper to `3.3V` |
| Self-Test Signal | `PA0 (ADC1_IN0)` | `PA6 (TIM3_CH1)` | Single jumper wire for `1 kHz` square-wave self-test |

## Quick Start

### 1. Build & Flash Firmware

Requires `arm-none-eabi-gcc`, GNU `make`, and `pyocd` (or download the prebuilt `stm32-virtual-scope.hex` from [Releases](https://github.com/shirleychan0428/stm32-virtual-scope/releases)).

```bash
cd firmware
make          # outputs build/stm32-virtual-scope.{elf,hex,bin}
make flash    # flashes via ST-Link V2 using pyOCD
```

### 2. Run the Python Host

Works on Windows/Linux/macOS (Python 3.10+). No hardware required to try **Mock Generator** mode.

```bash
cd host
python -m venv .venv
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
# Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
python app.py
```

To connect real hardware: switch **Source** to `Serial (UART)` (USB-UART/CH340 ports are prioritized automatically), keep `921600` bps, and click **Connect**.

### 3. Run Unit Tests

```bash
cd host
python -m unittest discover -s tests -v
```

## Roadmap

- [x] **v0.1.0**: TIM2-triggered ADC1 + DMA capture, 921600 bps CRC-16 binary protocol, PyQtGraph real-time viewer, edge trigger, auto measurements, FFT spectrum, mock mode.
- [ ] **v0.2.0**: Dual-channel capture / USB CDC link upgrade, 8-channel GPIO logic analyzer (`TIM + DMA -> GPIO IDR`), UART & I2C protocol decoder.
- [ ] **v1.0.0**: FreeRTOS task architecture, on-board 0.96" OLED status readout, full documentation & demo video.

## Repository Structure

```text
.
├── firmware/   # STM32F103C8T6 firmware (SPL V3.6.0 + arm-none-eabi-gcc + Makefile)
├── host/       # Python host app (PyQt6 + PyQtGraph + pyserial + numpy) & unit tests
└── docs/       # Binary protocol specification & real hardware screenshots
```

## License

MIT License — see [LICENSE](LICENSE).
