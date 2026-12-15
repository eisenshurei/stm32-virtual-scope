"""STM32 Virtual Scope — PyQt6 + PyQtGraph Real-Time Oscilloscope & 8-CH Logic Analyzer."""

from __future__ import annotations

import queue
import sys
import time
from pathlib import Path
from typing import List, Optional

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

from scope.decoders import (
    decode_i2c,
    decode_spi,
    decode_uart,
    format_i2c_summary,
    format_spi_summary,
    format_uart_summary,
)
from scope.dsp import compute_fft, compute_measurements, raw_to_volts, slice_triggered
from scope.exporter import export_analog_csv, export_logic_csv
from scope.protocol import (
    EDGE_FALLING,
    EDGE_RISING,
    MODE_LOGIC_DEMO,
    MODE_LOGIC_PASSIVE,
    MODE_OSC,
    TRIG_AUTO,
    TRIG_NORMAL,
    TRIG_OFF,
    AnalogFrame,
    InfoFrame,
    LogicFrame,
    ScopeFrame,
    cmd_get_info,
    cmd_set_mode,
    cmd_set_sample_rate,
    cmd_set_trigger,
    cmd_single_capture,
    cmd_start_continuous,
    cmd_stop,
)
from scope.sources import MockLogicSource, MockSource, SerialSource, list_serial_ports

OSC_SAMPLE_RATES = [10_000, 20_000, 50_000, 100_000, 200_000, 500_000]
LOGIC_SAMPLE_RATES = [100_000, 200_000, 500_000, 1_000_000]
BAUD_RATES = [921600, 1500000, 2000000, 460800, 115200]

LOGIC_CH_NAMES = [
    "CH0 (PB8 / SCL)",
    "CH1 (PB9 / SDA)",
    "CH2 (PB10 / UART)",
    "CH3 (PB11)",
    "CH4 (PB12 / CS)",
    "CH5 (PB13 / SCK)",
    "CH6 (PB14 / MISO)",
    "CH7 (PB15 / MOSI)",
]
LOGIC_CH_COLORS = [
    "#38bdf8",
    "#34d399",
    "#fbbf24",
    "#a78bfa",
    "#fb7185",
    "#2dd4bf",
    "#f97316",
    "#94a3b8",
]


class ScopeWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("STM32 Virtual Scope & Logic Analyzer (v0.2-dev)")
        self.resize(1200, 780)

        self._running = True
        self._single_armed = False
        self._last_seq: Optional[int] = None
        self._dropped_frames = 0
        self._fps_count = 0
        self._fps_t0 = time.perf_counter()
        self._current_fps = 0.0

        self._mock_osc = MockSource(sample_rate_hz=100_000, frame_samples=1024, signal_freq_hz=1000.0)
        self._mock_logic = MockLogicSource(sample_rate_hz=500_000, frame_samples=2048)
        self._serial: Optional[SerialSource] = None
        self._serial_queue: queue.Queue[ScopeFrame] = queue.Queue(maxsize=32)
        self._logic_annotations: List[pg.TextItem] = []
        self._logic_auto_framed = False
        self._last_frame: Optional[ScopeFrame] = None
        self._vdda_volts: float = 3.300
        self._device_info: Optional[InfoFrame] = None
        self._last_osc_base_text = "Waiting for frames..."
        self._last_logic_base_text = "Waiting for frames..."

        self._build_ui()
        self._refresh_ports()
        self._populate_rates_for_mode()

        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(33)  # ~30 FPS
        self._timer.timeout.connect(self._on_tick)
        self._timer.start()

    def _build_ui(self) -> None:
        pg.setConfigOptions(antialias=True, background="#11161d", foreground="#d8e1eb")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # --- Row 1: Instrument Mode, Source, Rate, Capture ---
        row1 = QtWidgets.QHBoxLayout()

        row1.addWidget(QtWidgets.QLabel("Mode:"))
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItem("Oscilloscope (CH1)", MODE_OSC)
        self.mode_combo.addItem("Logic 8-CH (I2C/UART/SPI)", MODE_LOGIC_DEMO)
        self.mode_combo.addItem("Logic 8-CH (Passive)", MODE_LOGIC_PASSIVE)
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        row1.addWidget(self.mode_combo)

        row1.addSpacing(8)
        row1.addWidget(QtWidgets.QLabel("Source:"))
        self.source_combo = QtWidgets.QComboBox()
        self.source_combo.addItems(["Mock Generator", "Serial (UART)"])
        self.source_combo.currentIndexChanged.connect(self._on_source_changed)
        row1.addWidget(self.source_combo)

        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(86)
        row1.addWidget(self.port_combo)

        self.baud_combo = QtWidgets.QComboBox()
        for b in BAUD_RATES:
            self.baud_combo.addItem(f"{b}", b)
        row1.addWidget(self.baud_combo)

        self.refresh_btn = QtWidgets.QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self._refresh_ports)
        row1.addWidget(self.refresh_btn)

        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_serial_connection)
        row1.addWidget(self.connect_btn)

        row1.addSpacing(8)
        row1.addWidget(QtWidgets.QLabel("Rate:"))
        self.rate_combo = QtWidgets.QComboBox()
        self.rate_combo.currentIndexChanged.connect(self._on_sample_rate_changed)
        row1.addWidget(self.rate_combo)

        self.run_btn = QtWidgets.QPushButton("Pause")
        self.run_btn.clicked.connect(self._toggle_run)
        row1.addWidget(self.run_btn)

        self.single_btn = QtWidgets.QPushButton("Single")
        self.single_btn.clicked.connect(self._trigger_single)
        row1.addWidget(self.single_btn)

        self.shot_btn = QtWidgets.QPushButton("Save PNG")
        self.shot_btn.clicked.connect(self._save_screenshot)
        row1.addWidget(self.shot_btn)

        self.csv_btn = QtWidgets.QPushButton("Export CSV")
        self.csv_btn.clicked.connect(self._export_csv)
        row1.addWidget(self.csv_btn)

        row1.addStretch(1)
        root.addLayout(row1)

        # --- Row 2: Mode-specific controls (stacked) ---
        self.ctrl_stack = QtWidgets.QStackedWidget()
        self.ctrl_stack.setMaximumHeight(34)

        # Controls page 0: Oscilloscope
        osc_ctrl_w = QtWidgets.QWidget()
        osc_ctrl = QtWidgets.QHBoxLayout(osc_ctrl_w)
        osc_ctrl.setContentsMargins(0, 0, 0, 0)
        self.mock_wave_label = QtWidgets.QLabel("Mock Wave:")
        osc_ctrl.addWidget(self.mock_wave_label)
        self.wave_combo = QtWidgets.QComboBox()
        self.wave_combo.addItems(["sine", "triangle", "square"])
        self.wave_combo.currentTextChanged.connect(self._on_mock_changed)
        osc_ctrl.addWidget(self.wave_combo)

        self.mock_freq_label = QtWidgets.QLabel("Freq (Hz):")
        osc_ctrl.addWidget(self.mock_freq_label)
        self.freq_spin = QtWidgets.QSpinBox()
        self.freq_spin.setRange(50, 25_000)
        self.freq_spin.setSingleStep(100)
        self.freq_spin.setValue(1000)
        self.freq_spin.valueChanged.connect(self._on_mock_changed)
        osc_ctrl.addWidget(self.freq_spin)

        osc_ctrl.addSpacing(14)
        osc_ctrl.addWidget(QtWidgets.QLabel("HW Trig:"))
        self.hw_trig_combo = QtWidgets.QComboBox()
        self.hw_trig_combo.addItem("AUTO (25% Pre)", TRIG_AUTO)
        self.hw_trig_combo.addItem("NORMAL (25% Pre)", TRIG_NORMAL)
        self.hw_trig_combo.addItem("OFF (SW Trig)", TRIG_OFF)
        self.hw_trig_combo.currentIndexChanged.connect(self._send_hw_trigger)
        osc_ctrl.addWidget(self.hw_trig_combo)

        self.edge_combo = QtWidgets.QComboBox()
        self.edge_combo.addItems(["rising", "falling"])
        self.edge_combo.currentIndexChanged.connect(self._send_hw_trigger)
        osc_ctrl.addWidget(self.edge_combo)

        osc_ctrl.addWidget(QtWidgets.QLabel("Level (V):"))
        self.trig_spin = QtWidgets.QDoubleSpinBox()
        self.trig_spin.setRange(0.0, 3.3)
        self.trig_spin.setSingleStep(0.1)
        self.trig_spin.setValue(1.65)
        self.trig_spin.valueChanged.connect(self._on_trig_level_changed)
        osc_ctrl.addWidget(self.trig_spin)

        osc_ctrl.addSpacing(14)
        self.fft_chk = QtWidgets.QCheckBox("Show FFT")
        self.fft_chk.setChecked(True)
        self.fft_chk.toggled.connect(self._on_fft_toggled)
        osc_ctrl.addWidget(self.fft_chk)

        osc_ctrl.addSpacing(10)
        self.osc_cursor_chk = QtWidgets.QCheckBox("Cursors (Δt / ΔV)")
        self.osc_cursor_chk.setChecked(False)
        self.osc_cursor_chk.toggled.connect(self._on_osc_cursors_toggled)
        osc_ctrl.addWidget(self.osc_cursor_chk)
        osc_ctrl.addStretch(1)
        self.ctrl_stack.addWidget(osc_ctrl_w)

        # Controls page 1: Logic Analyzer
        logic_ctrl_w = QtWidgets.QWidget()
        logic_ctrl = QtWidgets.QHBoxLayout(logic_ctrl_w)
        logic_ctrl.setContentsMargins(0, 0, 0, 0)
        self.decode_i2c_chk = QtWidgets.QCheckBox("Decode I2C (CH0=SCL, CH1=SDA)")
        self.decode_i2c_chk.setChecked(True)
        logic_ctrl.addWidget(self.decode_i2c_chk)

        logic_ctrl.addSpacing(10)
        self.decode_uart_chk = QtWidgets.QCheckBox("UART (CH2)")
        self.decode_uart_chk.setChecked(True)
        logic_ctrl.addWidget(self.decode_uart_chk)

        logic_ctrl.addSpacing(10)
        self.decode_spi_chk = QtWidgets.QCheckBox("SPI (CH4-7: CS/SCK/MISO/MOSI)")
        self.decode_spi_chk.setChecked(True)
        logic_ctrl.addWidget(self.decode_spi_chk)

        logic_ctrl.addSpacing(10)
        self.logic_cursor_chk = QtWidgets.QCheckBox("Time Cursors (Δt)")
        self.logic_cursor_chk.setChecked(False)
        self.logic_cursor_chk.toggled.connect(self._on_logic_cursors_toggled)
        logic_ctrl.addWidget(self.logic_cursor_chk)

        logic_ctrl.addSpacing(8)
        self.logic_fit_btn = QtWidgets.QPushButton("Fit Active")
        self.logic_fit_btn.clicked.connect(self._fit_logic_active_window)
        logic_ctrl.addWidget(self.logic_fit_btn)

        logic_ctrl.addSpacing(10)
        logic_ctrl.addWidget(
            QtWidgets.QLabel("Tip: Mouse wheel zooms X-axis; drag to pan.")
        )
        logic_ctrl.addStretch(1)
        self.ctrl_stack.addWidget(logic_ctrl_w)

        root.addWidget(self.ctrl_stack)

        # --- Plot Stack: Page 0 = Oscilloscope, Page 1 = 8-CH Logic Analyzer ---
        self.view_stack = QtWidgets.QStackedWidget()

        # Page 0: Time domain + FFT
        osc_page = QtWidgets.QWidget()
        osc_lay = QtWidgets.QVBoxLayout(osc_page)
        osc_lay.setContentsMargins(0, 0, 0, 0)
        osc_lay.setSpacing(6)

        self.time_plot = pg.PlotWidget(title="Time Domain (CH1: 0–3.3 V)")
        self.time_plot.showGrid(x=True, y=True, alpha=0.25)
        self.time_plot.setLabel("left", "Voltage", units="V")
        self.time_plot.setLabel("bottom", "Time", units="ms")
        self.time_plot.setYRange(-0.1, 3.4)
        self.time_curve = self.time_plot.plot(pen=pg.mkPen("#38bdf8", width=2))
        self.trig_line = pg.InfiniteLine(
            pos=1.65, angle=0, pen=pg.mkPen("#f59e0b", width=1, style=QtCore.Qt.PenStyle.DashLine)
        )
        self.time_plot.addItem(self.trig_line)
        self.pre_trig_line = pg.InfiniteLine(
            pos=2.56, angle=90, pen=pg.mkPen("#10b981", width=1, style=QtCore.Qt.PenStyle.DotLine),
            label="HW Trig (25%)", labelOpts={"position": 0.92, "color": "#10b981"}
        )
        self.time_plot.addItem(self.pre_trig_line)

        # Interactive Oscilloscope Cursors (T1/T2 vertical, V1/V2 horizontal)
        t_pen = pg.mkPen("#22d3ee", width=1.4, style=QtCore.Qt.PenStyle.DashDotLine)
        v_pen = pg.mkPen("#f472b6", width=1.4, style=QtCore.Qt.PenStyle.DashDotLine)
        self.osc_t1 = pg.InfiniteLine(pos=1.0, angle=90, movable=True, pen=t_pen, label="T1={value:.3f}ms")
        self.osc_t2 = pg.InfiniteLine(pos=2.0, angle=90, movable=True, pen=t_pen, label="T2={value:.3f}ms")
        self.osc_v1 = pg.InfiniteLine(pos=0.5, angle=0, movable=True, pen=v_pen, label="V1={value:.2f}V")
        self.osc_v2 = pg.InfiniteLine(pos=2.8, angle=0, movable=True, pen=v_pen, label="V2={value:.2f}V")
        for cur in (self.osc_t1, self.osc_t2, self.osc_v1, self.osc_v2):
            cur.setVisible(False)
            cur.sigPositionChanged.connect(self._refresh_readout_bar)
            self.time_plot.addItem(cur)
        osc_lay.addWidget(self.time_plot, stretch=3)

        self.fft_plot = pg.PlotWidget(title="FFT Spectrum (Hann Window)")
        self.fft_plot.showGrid(x=True, y=True, alpha=0.25)
        self.fft_plot.setLabel("left", "Magnitude", units="dBV")
        self.fft_plot.setLabel("bottom", "Frequency", units="Hz")
        self.fft_plot.setYRange(-80, 10)
        self.fft_curve = self.fft_plot.plot(pen=pg.mkPen("#a78bfa", width=1.6))
        osc_lay.addWidget(self.fft_plot, stretch=2)
        self.view_stack.addWidget(osc_page)

        # Page 1: 8-Channel Logic Analyzer
        logic_page = QtWidgets.QWidget()
        logic_lay = QtWidgets.QVBoxLayout(logic_page)
        logic_lay.setContentsMargins(0, 0, 0, 0)
        logic_lay.setSpacing(6)

        self.logic_plot = pg.PlotWidget(title="8-Channel Logic Analyzer (GPIOB: PB8–PB15)")
        self.logic_plot.showGrid(x=True, y=False, alpha=0.25)
        self.logic_plot.setLabel("bottom", "Time", units="ms")
        self.logic_plot.setYRange(-0.5, 15.3)
        self.logic_plot.setMouseEnabled(x=True, y=False)
        left_axis = self.logic_plot.getAxis("left")
        ticks = [((7 - ch) * 1.85 + 0.38, LOGIC_CH_NAMES[ch]) for ch in range(8)]
        left_axis.setTicks([ticks])
        left_axis.setWidth(130)

        self.logic_curves: List[pg.PlotDataItem] = []
        for ch in range(8):
            curve = self.logic_plot.plot(pen=pg.mkPen(LOGIC_CH_COLORS[ch], width=1.8))
            self.logic_curves.append(curve)

        # Interactive Logic Time Cursors (T1/T2 vertical)
        lt_pen = pg.mkPen("#22d3ee", width=1.4, style=QtCore.Qt.PenStyle.DashDotLine)
        self.logic_t1 = pg.InfiniteLine(pos=0.5, angle=90, movable=True, pen=lt_pen, label="T1={value:.3f}ms")
        self.logic_t2 = pg.InfiniteLine(pos=1.0, angle=90, movable=True, pen=lt_pen, label="T2={value:.3f}ms")
        for cur in (self.logic_t1, self.logic_t2):
            cur.setVisible(False)
            cur.sigPositionChanged.connect(self._refresh_readout_bar)
            self.logic_plot.addItem(cur)
        logic_lay.addWidget(self.logic_plot, stretch=1)
        self.view_stack.addWidget(logic_page)

        root.addWidget(self.view_stack, stretch=1)

        # --- Measurements / Decoder Readout Bar ---
        self.meas_label = QtWidgets.QLabel("Waiting for frames...")
        self.meas_label.setWordWrap(True)
        self.meas_label.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 13px; padding: 6px 10px; "
            "background: #1b222c; color: #e2e8f0; border-radius: 4px;"
        )
        root.addWidget(self.meas_label)

        self._on_source_changed()

    def _current_mode(self) -> int:
        return int(self.mode_combo.currentData())

    def _is_logic_mode(self) -> bool:
        return self._current_mode() != MODE_OSC

    def _is_mock(self) -> bool:
        return self.source_combo.currentIndex() == 0

    def _reset_stream_stats(self) -> None:
        self._last_seq = None
        self._dropped_frames = 0
        self._logic_auto_framed = False
        while not self._serial_queue.empty():
            try:
                self._serial_queue.get_nowait()
            except queue.Empty:
                break

    def _populate_rates_for_mode(self) -> None:
        self.rate_combo.blockSignals(True)
        self.rate_combo.clear()
        if self._is_logic_mode():
            for r in LOGIC_SAMPLE_RATES:
                label = "1 MSps" if r == 1_000_000 else f"{r // 1000} kSps"
                self.rate_combo.addItem(label, r)
            self.rate_combo.setCurrentIndex(2)  # 500 kSps
        else:
            for r in OSC_SAMPLE_RATES:
                self.rate_combo.addItem(f"{r // 1000} kSps", r)
            self.rate_combo.setCurrentIndex(3)  # 100 kSps
        self.rate_combo.blockSignals(False)

    def _on_mode_changed(self) -> None:
        is_logic = self._is_logic_mode()
        self.ctrl_stack.setCurrentIndex(1 if is_logic else 0)
        self.view_stack.setCurrentIndex(1 if is_logic else 0)
        self._populate_rates_for_mode()
        self._reset_stream_stats()
        self._logic_auto_framed = False

        rate = int(self.rate_combo.currentData())
        if is_logic:
            self._mock_logic.sample_rate_hz = rate
        else:
            self._mock_osc.sample_rate_hz = rate

        if self._serial is not None:
            self._serial.write(cmd_set_mode(self._current_mode()))
            self._serial.write(cmd_set_sample_rate(rate))
            if self._running:
                self._serial.write(cmd_start_continuous())

    def _on_source_changed(self) -> None:
        mock = self._is_mock()
        for w in (self.port_combo, self.baud_combo, self.refresh_btn, self.connect_btn):
            w.setEnabled(not mock)
        for w in (self.mock_wave_label, self.wave_combo, self.mock_freq_label, self.freq_spin):
            w.setEnabled(mock)
        if mock and self._serial is not None:
            self._disconnect_serial()
        self._reset_stream_stats()

    def _refresh_ports(self) -> None:
        self.port_combo.clear()
        ports = list_serial_ports()
        if ports:
            self.port_combo.addItems(ports)
        else:
            self.port_combo.addItem("(no COM ports)")

    def _toggle_serial_connection(self) -> None:
        if self._serial is not None:
            self._disconnect_serial()
            return
        port = self.port_combo.currentText()
        if not port or port.startswith("("):
            self.statusBar().showMessage("No serial port selected.", 3000)
            return
        try:
            self._reset_stream_stats()
            baud = int(self.baud_combo.currentData())
            self._serial = SerialSource(
                port=port,
                baudrate=baud,
                on_frame=self._enqueue_serial_frame,
                on_error=lambda msg: QtCore.QMetaObject.invokeMethod(
                    self, "_show_status", QtCore.Qt.ConnectionType.QueuedConnection, QtCore.Q_ARG(str, f"Serial error: {msg}")
                ),
            )
            self._serial.start()
            self._serial.write(cmd_set_mode(self._current_mode()))
            self._serial.write(cmd_set_sample_rate(int(self.rate_combo.currentData())))
            self._send_hw_trigger()
            self._serial.write(cmd_get_info())
            self._serial.write(cmd_start_continuous())
            self.connect_btn.setText("Disconnect")
            self.statusBar().showMessage(f"Connected to {port} @ {baud} bps (handshaking...)", 3000)
        except Exception as exc:
            self._serial = None
            self.statusBar().showMessage(f"Failed to open {port}: {exc}", 5000)

    def _disconnect_serial(self) -> None:
        if self._serial is not None:
            try:
                self._serial.write(cmd_stop())
            except Exception:
                pass
            self._serial.stop()
            self._serial = None
        self.connect_btn.setText("Connect")
        self.statusBar().showMessage("Disconnected", 2000)

    def _enqueue_serial_frame(self, frame: ScopeFrame) -> None:
        try:
            self._serial_queue.put_nowait(frame)
        except queue.Full:
            try:
                self._serial_queue.get_nowait()
            except queue.Empty:
                pass
            self._serial_queue.put_nowait(frame)

    @QtCore.pyqtSlot(str)
    def _show_status(self, msg: str) -> None:
        self.statusBar().showMessage(msg, 4000)

    def _on_sample_rate_changed(self) -> None:
        data = self.rate_combo.currentData()
        if data is None:
            return
        rate = int(data)
        if self._is_logic_mode():
            self._mock_logic.sample_rate_hz = rate
        else:
            self._mock_osc.sample_rate_hz = rate
        if self._serial is not None:
            self._serial.write(cmd_set_sample_rate(rate))

    def _on_mock_changed(self) -> None:
        self._mock_osc.waveform = self.wave_combo.currentText()  # type: ignore[assignment]
        self._mock_osc.signal_freq_hz = float(self.freq_spin.value())

    def _on_trig_level_changed(self, val: float) -> None:
        self.trig_line.setValue(val)
        self._send_hw_trigger()

    def _send_hw_trigger(self) -> None:
        if self._serial is None:
            return
        tmode = int(self.hw_trig_combo.currentData())
        edge = EDGE_FALLING if self.edge_combo.currentText() == "falling" else EDGE_RISING
        level_raw = int(round((self.trig_spin.value() / max(0.5, self._vdda_volts)) * 4095.0))
        self._serial.write(cmd_set_trigger(tmode, edge, level_raw))

    def _on_fft_toggled(self, checked: bool) -> None:
        self.fft_plot.setVisible(checked)

    def _on_osc_cursors_toggled(self, checked: bool) -> None:
        for cur in (self.osc_t1, self.osc_t2, self.osc_v1, self.osc_v2):
            cur.setVisible(checked)
        self._refresh_readout_bar()

    def _on_logic_cursors_toggled(self, checked: bool) -> None:
        for cur in (self.logic_t1, self.logic_t2):
            cur.setVisible(checked)
        self._refresh_readout_bar()

    def _fit_logic_active_window(self) -> None:
        if isinstance(self._last_frame, LogicFrame):
            bits = self._last_frame.samples_bits
            diffs = np.flatnonzero(np.diff(bits) != 0)
            dt_ms = 1000.0 / float(self._last_frame.sample_rate_hz)
            if diffs.size >= 2:
                span = max(100, int(diffs[-1] - diffs[0]))
                pad = max(30, span // 12)
                x0 = max(0.0, (int(diffs[0]) - pad) * dt_ms)
                x1 = min((bits.size - 1) * dt_ms, (int(diffs[-1]) + pad) * dt_ms)
                self.logic_plot.setXRange(x0, x1, padding=0.02)
            else:
                self.logic_plot.setXRange(0.0, (bits.size - 1) * dt_ms, padding=0.02)

    def _cursor_suffix(self) -> str:
        if not self._is_logic_mode() and self.osc_cursor_chk.isChecked():
            dt_ms = abs(self.osc_t2.value() - self.osc_t1.value())
            dv = abs(self.osc_v2.value() - self.osc_v1.value())
            inv_t = f"{1000.0 / dt_ms:.1f} Hz" if dt_ms > 1e-6 else "-- Hz"
            return f"   ||   Δt: {dt_ms:.3f} ms ({inv_t})  |  ΔV: {dv:.3f} V"
        if self._is_logic_mode() and self.logic_cursor_chk.isChecked():
            dt_ms = abs(self.logic_t2.value() - self.logic_t1.value())
            inv_t = f"{1000.0 / dt_ms:.1f} Hz" if dt_ms > 1e-6 else "-- Hz"
            return f"   ||   Δt: {dt_ms:.3f} ms ({inv_t})"
        return ""

    def _refresh_readout_bar(self) -> None:
        base = self._last_logic_base_text if self._is_logic_mode() else self._last_osc_base_text
        self.meas_label.setText(base + self._cursor_suffix())

    def _export_csv(self) -> None:
        if self._last_frame is None:
            self.statusBar().showMessage("No captured frame to export yet.", 3000)
            return
        out_dir = Path(__file__).resolve().parent.parent / "docs" / "exports"
        ts = time.strftime("%Y%m%d_%H%M%S")
        if isinstance(self._last_frame, AnalogFrame):
            out = export_analog_csv(
                out_dir / f"osc_{ts}.csv",
                self._last_frame.sample_rate_hz,
                raw_to_volts(self._last_frame.samples_raw),
            )
        else:
            out = export_logic_csv(
                out_dir / f"logic_{ts}.csv",
                self._last_frame.sample_rate_hz,
                self._last_frame.samples_bits,
            )
        self.statusBar().showMessage(f"Exported CSV: {out}", 5000)

    def _toggle_run(self) -> None:
        self._running = not self._running
        self.run_btn.setText("Pause" if self._running else "Run")
        if self._serial is not None:
            self._serial.write(cmd_start_continuous() if self._running else cmd_stop())

    def _trigger_single(self) -> None:
        self._running = False
        self._single_armed = True
        self.run_btn.setText("Run")
        if self._serial is not None:
            self._serial.write(cmd_single_capture())

    def _save_screenshot(self) -> None:
        out_dir = Path(__file__).resolve().parent.parent / "docs" / "screenshots"
        out_dir.mkdir(parents=True, exist_ok=True)
        prefix = "logic" if self._is_logic_mode() else "scope"
        fname = f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}.png"
        out_path = out_dir / fname
        pixmap = self.grab()
        if pixmap.save(str(out_path)):
            self.statusBar().showMessage(f"Saved screenshot: {out_path}", 5000)
        else:
            self.statusBar().showMessage("Failed to save screenshot.", 4000)

    def _on_tick(self) -> None:
        if not self._running and not self._single_armed:
            return

        frame: Optional[ScopeFrame] = None
        if self._is_mock():
            frame = self._mock_logic.next_frame() if self._is_logic_mode() else self._mock_osc.next_frame()
        else:
            while not self._serial_queue.empty():
                cand = self._serial_queue.get_nowait()
                if isinstance(cand, InfoFrame):
                    self._handle_info_frame(cand)
                elif self._is_logic_mode() and isinstance(cand, LogicFrame):
                    frame = cand
                elif not self._is_logic_mode() and isinstance(cand, AnalogFrame):
                    frame = cand

        if frame is None:
            return

        if self._single_armed:
            self._single_armed = False

        if isinstance(frame, AnalogFrame):
            self._last_frame = frame
            self._render_analog_frame(frame)
        else:
            self._last_frame = frame
            self._render_logic_frame(frame)

    def _update_fps_and_drops(self, seq: int) -> int:
        if self._serial is not None:
            dropped = self._serial.dropped_frames
        else:
            if self._last_seq is not None:
                expected = (self._last_seq + 1) & 0xFF
                if seq != expected:
                    self._dropped_frames += (seq - expected) & 0xFF
            self._last_seq = seq
            dropped = self._dropped_frames

        self._fps_count += 1
        now = time.perf_counter()
        if now - self._fps_t0 >= 0.5:
            self._current_fps = self._fps_count / (now - self._fps_t0)
            self._fps_count = 0
            self._fps_t0 = now
        return dropped

    def _handle_info_frame(self, info: InfoFrame) -> None:
        self._device_info = info
        if 2.5 <= info.vdda_volts <= 3.7:
            self._vdda_volts = info.vdda_volts
        self.statusBar().showMessage(
            f"STM32 {info.version_str} | VREFINT VDDA={info.vdda_volts:.3f} V | RTOS Heap={info.free_heap} B",
            6000,
        )

    def _render_analog_frame(self, frame: AnalogFrame) -> None:
        dropped = self._update_fps_and_drops(frame.seq)

        volts = raw_to_volts(frame.samples_raw, vref=self._vdda_volts)
        hw_trig_active = (not self._is_mock()) and (int(self.hw_trig_combo.currentData()) != TRIG_OFF)
        if hw_trig_active:
            # Hardware circular DMA already placed the trigger edge at index 256 (25% pre-trigger)
            windowed = volts
            triggered = True
            self.pre_trig_line.setVisible(True)
            self.pre_trig_line.setValue(256.0 * 1000.0 / float(frame.sample_rate_hz))
        else:
            self.pre_trig_line.setVisible(False)
            display_len = min(512, volts.size)
            windowed, triggered = slice_triggered(
                volts,
                window_len=display_len,
                level=self.trig_spin.value(),
                edge=self.edge_combo.currentText(),  # type: ignore[arg-type]
                enabled=True,
            )

        t_ms = np.arange(windowed.size, dtype=np.float64) * (1000.0 / float(frame.sample_rate_hz))
        self.time_curve.setData(t_ms, windowed)

        if self.fft_chk.isChecked():
            freqs, mag_db = compute_fft(volts, frame.sample_rate_hz)
            self.fft_curve.setData(freqs, mag_db)

        meas = compute_measurements(volts, frame.sample_rate_hz)
        freq_str = f"{meas.freq_hz:8.1f} Hz" if meas.freq_hz is not None else "     -- Hz"
        trig_mode_val = int(self.hw_trig_combo.currentData())
        if hw_trig_active:
            trig_str = "HW-NORM" if trig_mode_val == TRIG_NORMAL else "HW-AUTO"
        else:
            trig_str = "SW-LOCK" if triggered else "SW-AUTO"
        self._last_osc_base_text = (
            f"Freq: {freq_str}  |  Vpp: {meas.v_pp:.3f} V  |  "
            f"Vmax: {meas.v_max:.3f} V  |  Vmin: {meas.v_min:.3f} V  |  "
            f"VDDA: {self._vdda_volts:.3f} V  |  Trig: {trig_str}  |  "
            f"FPS: {self._current_fps:4.1f}  |  Drop: {dropped}"
        )
        self._refresh_readout_bar()

    def _clear_logic_annotations(self) -> None:
        for item in self._logic_annotations:
            self.logic_plot.removeItem(item)
        self._logic_annotations.clear()

    def _render_logic_frame(self, frame: LogicFrame) -> None:
        dropped = self._update_fps_and_drops(frame.seq)
        bits = frame.samples_bits
        n = bits.size
        t_ms = np.arange(n, dtype=np.float64) * (1000.0 / float(frame.sample_rate_hz))

        # Step-plot each of the 8 channels stacked vertically with generous row spacing
        row_pitch = 1.85
        wave_h = 0.78
        for ch in range(8):
            ch_vals = ((bits >> ch) & 1).astype(np.float64)
            y_base = (7 - ch) * row_pitch
            tx = np.repeat(t_ms, 2)[1:]
            ty = np.repeat(y_base + ch_vals * wave_h, 2)[:-1]
            self.logic_curves[ch].setData(tx, ty)

        # Auto-zoom once onto the active bus burst so all 3 protocols are crisp and uncrowded
        if not self._logic_auto_framed:
            self._logic_auto_framed = True
            self._fit_logic_active_window()

        # Decode protocols & overlay non-overlapping labels above their respective signal lanes
        self._clear_logic_annotations()
        summaries: List[str] = []

        if self.decode_i2c_chk.isChecked():
            scl = (bits >> 0) & 1
            sda = (bits >> 1) & 1
            i2c_events = decode_i2c(scl, sda)
            summaries.append(format_i2c_summary(i2c_events))
            y_i2c = 7 * row_pitch + 1.15
            for ev in i2c_events[:24]:
                mid_t = 0.5 * (t_ms[ev.start_idx] + t_ms[ev.end_idx])
                color = "#34d399" if ev.ack is True else ("#f87171" if ev.ack is False else "#38bdf8")
                txt = pg.TextItem(ev.label, color=color, anchor=(0.5, 0.5))
                txt.setPos(mid_t, y_i2c)
                self.logic_plot.addItem(txt)
                self._logic_annotations.append(txt)

        if self.decode_uart_chk.isChecked():
            uart_ch = (bits >> 2) & 1
            uart_bytes = decode_uart(uart_ch, frame.sample_rate_hz, baudrate=115200)
            summaries.append(format_uart_summary(uart_bytes))
            y_uart = 5 * row_pitch + 1.15
            for b in uart_bytes[:24]:
                mid_t = 0.5 * (t_ms[b.start_idx] + t_ms[b.end_idx])
                short_lbl = chr(b.value) if 32 <= b.value <= 126 else f"{b.value:02X}"
                txt = pg.TextItem(short_lbl, color="#fbbf24" if b.framing_ok else "#f87171", anchor=(0.5, 0.5))
                txt.setPos(mid_t, y_uart)
                self.logic_plot.addItem(txt)
                self._logic_annotations.append(txt)

        if self.decode_spi_chk.isChecked():
            spi_cs = (bits >> 4) & 1
            spi_sck = (bits >> 5) & 1
            spi_miso = (bits >> 6) & 1
            spi_mosi = (bits >> 7) & 1
            spi_bytes = decode_spi(spi_cs, spi_sck, spi_miso, spi_mosi)
            summaries.append(format_spi_summary(spi_bytes))
            y_miso = 1 * row_pitch + 1.15  # cleanly above CH6 (MISO)
            y_mosi = 0 * row_pitch + 1.15  # cleanly above CH7 (MOSI)
            for sb in spi_bytes[:16]:
                mid_t = 0.5 * (t_ms[sb.start_idx] + t_ms[sb.end_idx])
                t_miso = pg.TextItem(f"{sb.miso:02X}", color="#f97316", anchor=(0.5, 0.5))
                t_miso.setPos(mid_t, y_miso)
                self.logic_plot.addItem(t_miso)
                self._logic_annotations.append(t_miso)

                t_mosi = pg.TextItem(f"{sb.mosi:02X}", color="#cbd5e1", anchor=(0.5, 0.5))
                t_mosi.setPos(mid_t, y_mosi)
                self.logic_plot.addItem(t_mosi)
                self._logic_annotations.append(t_mosi)

        meta = f"Rate: {frame.sample_rate_hz // 1000} kSps  |  Samples: {n}  |  FPS: {self._current_fps:4.1f}  |  Drop: {dropped}"
        self._last_logic_base_text = "   |   ".join(summaries + [meta])
        self._refresh_readout_bar()

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self._disconnect_serial()
        super().closeEvent(event)


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    win = ScopeWindow()
    win.show()
    win.raise_()
    win.activateWindow()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
