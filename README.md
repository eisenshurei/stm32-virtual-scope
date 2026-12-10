# STM32 Virtual Scope

A portable PC-based virtual instrument (oscilloscope + logic analyzer) built on **STM32F103C8T6** and **Python (PyQtGraph)**.

> Status: Work in progress — targeting **v0.1** (real-time waveform display, software edge trigger, auto measurements, FFT spectrum).

## Planned Features

- **v0.1 (Oscilloscope MVP)**
  - TIM-triggered ADC + DMA block capture (up to 4096 samples, 12-bit, 0–3.3 V)
  - Binary frame protocol with CRC verification over UART (CH340)
  - Python + PyQtGraph real-time viewer with mock signal generator mode
  - Software edge trigger, frequency / Vpp measurement, and FFT spectrum
- **v0.2+ (Logic Analyzer & High-Speed Link)**
  - USB CDC (or high-speed UART) throughput upgrade
  - 8-channel GPIO logic capture with UART / I2C protocol decoding
  - FreeRTOS task architecture & OLED status display

## Repository Structure

```text
.
├── firmware/   # STM32F103C8T6 firmware (SPL + arm-none-eabi-gcc + Makefile)
├── host/       # Python host application (PyQtGraph + pyserial + numpy)
└── docs/       # Protocol spec, wiring guide, and architecture notes
```

## Hardware Requirements

- STM32F103C8T6 minimum system board (0–3.3 V input only)
- ST-Link V2 debugger & CH340 USB-to-UART module
- Optional RC filter (10 kΩ + 100 nF) for on-board PWM test waveform generation

## License

MIT License — see [LICENSE](LICENSE).
