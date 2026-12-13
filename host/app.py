"""STM32 Virtual Scope — PyQt6 + PyQtGraph Real-Time Host Application."""

from __future__ import annotations

import queue
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

from scope.dsp import compute_fft, compute_measurements, raw_to_volts, slice_triggered
from scope.protocol import (
    AnalogFrame,
    cmd_set_sample_rate,
    cmd_single_capture,
    cmd_start_continuous,
    cmd_stop,
)
from scope.sources import MockSource, SerialSource, list_serial_ports


SAMPLE_RATES = [10_000, 20_000, 50_000, 100_000, 200_000, 500_000]
BAUD_RATES = [921600, 460800, 115200]


class ScopeWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("STM32 Virtual Scope (v0.1-dev)")
        self.resize(1160, 740)

        self._running = True
        self._single_armed = False
        self._last_seq: Optional[int] = None
        self._dropped_frames = 0
        self._fps_count = 0
        self._fps_t0 = time.perf_counter()
        self._current_fps = 0.0

        self._mock = MockSource(sample_rate_hz=100_000, frame_samples=1024, signal_freq_hz=1000.0)
        self._serial: Optional[SerialSource] = None
        self._serial_queue: queue.Queue[AnalogFrame] = queue.Queue(maxsize=32)

        self._build_ui()
        self._refresh_ports()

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

        # --- Row 1: Source & Capture controls ---
        row1 = QtWidgets.QHBoxLayout()
        row1.addWidget(QtWidgets.QLabel("Source:"))
        self.source_combo = QtWidgets.QComboBox()
        self.source_combo.addItems(["Mock Generator", "Serial (UART)"])
        self.source_combo.currentIndexChanged.connect(self._on_source_changed)
        row1.addWidget(self.source_combo)

        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(90)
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

        row1.addSpacing(12)
        row1.addWidget(QtWidgets.QLabel("Sample Rate:"))
        self.rate_combo = QtWidgets.QComboBox()
        for r in SAMPLE_RATES:
            self.rate_combo.addItem(f"{r // 1000} kSps", r)
        self.rate_combo.setCurrentIndex(3)  # 100 kSps
        self.rate_combo.currentIndexChanged.connect(self._on_sample_rate_changed)
        row1.addWidget(self.rate_combo)

        row1.addSpacing(12)
        self.run_btn = QtWidgets.QPushButton("Pause")
        self.run_btn.clicked.connect(self._toggle_run)
        row1.addWidget(self.run_btn)

        self.single_btn = QtWidgets.QPushButton("Single")
        self.single_btn.clicked.connect(self._trigger_single)
        row1.addWidget(self.single_btn)

        self.shot_btn = QtWidgets.QPushButton("Save PNG")
        self.shot_btn.clicked.connect(self._save_screenshot)
        row1.addWidget(self.shot_btn)

        row1.addStretch(1)
        root.addLayout(row1)

        # --- Row 2: Mock generator & Trigger controls ---
        row2 = QtWidgets.QHBoxLayout()

        self.mock_wave_label = QtWidgets.QLabel("Mock Wave:")
        row2.addWidget(self.mock_wave_label)
        self.wave_combo = QtWidgets.QComboBox()
        self.wave_combo.addItems(["sine", "triangle", "square"])
        self.wave_combo.currentTextChanged.connect(self._on_mock_changed)
        row2.addWidget(self.wave_combo)

        self.mock_freq_label = QtWidgets.QLabel("Freq (Hz):")
        row2.addWidget(self.mock_freq_label)
        self.freq_spin = QtWidgets.QSpinBox()
        self.freq_spin.setRange(50, 25_000)
        self.freq_spin.setSingleStep(100)
        self.freq_spin.setValue(1000)
        self.freq_spin.valueChanged.connect(self._on_mock_changed)
        row2.addWidget(self.freq_spin)

        row2.addSpacing(16)
        self.trig_chk = QtWidgets.QCheckBox("Trigger")
        self.trig_chk.setChecked(True)
        row2.addWidget(self.trig_chk)

        self.edge_combo = QtWidgets.QComboBox()
        self.edge_combo.addItems(["rising", "falling"])
        row2.addWidget(self.edge_combo)

        row2.addWidget(QtWidgets.QLabel("Level (V):"))
        self.trig_spin = QtWidgets.QDoubleSpinBox()
        self.trig_spin.setRange(0.0, 3.3)
        self.trig_spin.setSingleStep(0.1)
        self.trig_spin.setValue(1.65)
        self.trig_spin.valueChanged.connect(self._on_trig_level_changed)
        row2.addWidget(self.trig_spin)

        row2.addSpacing(16)
        self.fft_chk = QtWidgets.QCheckBox("Show FFT")
        self.fft_chk.setChecked(True)
        self.fft_chk.toggled.connect(self._on_fft_toggled)
        row2.addWidget(self.fft_chk)

        row2.addStretch(1)
        root.addLayout(row2)

        # --- Plots ---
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
        root.addWidget(self.time_plot, stretch=3)

        self.fft_plot = pg.PlotWidget(title="FFT Spectrum (Hann Window)")
        self.fft_plot.showGrid(x=True, y=True, alpha=0.25)
        self.fft_plot.setLabel("left", "Magnitude", units="dBV")
        self.fft_plot.setLabel("bottom", "Frequency", units="Hz")
        self.fft_plot.setYRange(-80, 10)
        self.fft_curve = self.fft_plot.plot(pen=pg.mkPen("#a78bfa", width=1.6))
        root.addWidget(self.fft_plot, stretch=2)

        # --- Measurements & Status Bar ---
        self.meas_label = QtWidgets.QLabel("Waiting for frames...")
        self.meas_label.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 13px; padding: 4px 8px; "
            "background: #1b222c; color: #e2e8f0; border-radius: 4px;"
        )
        root.addWidget(self.meas_label)

        self._on_source_changed()

    def _is_mock(self) -> bool:
        return self.source_combo.currentIndex() == 0

    def _reset_stream_stats(self) -> None:
        self._last_seq = None
        self._dropped_frames = 0
        while not self._serial_queue.empty():
            try:
                self._serial_queue.get_nowait()
            except queue.Empty:
                break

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
            self._serial.write(cmd_set_sample_rate(self.rate_combo.currentData()))
            self._serial.write(cmd_start_continuous())
            self.connect_btn.setText("Disconnect")
            self.statusBar().showMessage(f"Connected to {port} @ {baud} bps", 3000)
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

    def _enqueue_serial_frame(self, frame: AnalogFrame) -> None:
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
        rate = int(self.rate_combo.currentData())
        self._mock.sample_rate_hz = rate
        if self._serial is not None:
            self._serial.write(cmd_set_sample_rate(rate))

    def _on_mock_changed(self) -> None:
        self._mock.waveform = self.wave_combo.currentText()  # type: ignore[assignment]
        self._mock.signal_freq_hz = float(self.freq_spin.value())

    def _on_trig_level_changed(self, val: float) -> None:
        self.trig_line.setValue(val)

    def _on_fft_toggled(self, checked: bool) -> None:
        self.fft_plot.setVisible(checked)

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
        fname = f"scope_{time.strftime('%Y%m%d_%H%M%S')}.png"
        out_path = out_dir / fname
        pixmap = self.grab()
        if pixmap.save(str(out_path)):
            self.statusBar().showMessage(f"Saved screenshot: {out_path}", 5000)
        else:
            self.statusBar().showMessage("Failed to save screenshot.", 4000)

    def _on_tick(self) -> None:
        if not self._running and not self._single_armed:
            return

        frame: Optional[AnalogFrame] = None
        if self._is_mock():
            frame = self._mock.next_frame()
        else:
            while not self._serial_queue.empty():
                frame = self._serial_queue.get_nowait()

        if frame is None:
            return

        if self._single_armed:
            self._single_armed = False

        self._render_frame(frame)

    def _render_frame(self, frame: AnalogFrame) -> None:
        if self._serial is not None:
            dropped = self._serial.dropped_frames
        else:
            if self._last_seq is not None:
                expected = (self._last_seq + 1) & 0xFF
                if frame.seq != expected:
                    self._dropped_frames += (frame.seq - expected) & 0xFF
            self._last_seq = frame.seq
            dropped = self._dropped_frames

        volts = raw_to_volts(frame.samples_raw)
        display_len = min(512, volts.size)
        windowed, triggered = slice_triggered(
            volts,
            window_len=display_len,
            level=self.trig_spin.value(),
            edge=self.edge_combo.currentText(),  # type: ignore[arg-type]
            enabled=self.trig_chk.isChecked(),
        )

        t_ms = np.arange(windowed.size, dtype=np.float64) * (1000.0 / float(frame.sample_rate_hz))
        self.time_curve.setData(t_ms, windowed)

        if self.fft_chk.isChecked():
            freqs, mag_db = compute_fft(volts, frame.sample_rate_hz)
            self.fft_curve.setData(freqs, mag_db)

        meas = compute_measurements(volts, frame.sample_rate_hz)

        self._fps_count += 1
        now = time.perf_counter()
        if now - self._fps_t0 >= 0.5:
            self._current_fps = self._fps_count / (now - self._fps_t0)
            self._fps_count = 0
            self._fps_t0 = now

        freq_str = f"{meas.freq_hz:8.1f} Hz" if meas.freq_hz is not None else "     -- Hz"
        trig_str = "LOCKED" if triggered else ("FREE" if not self.trig_chk.isChecked() else "AUTO")
        self.meas_label.setText(
            f"Freq: {freq_str}  |  Vpp: {meas.v_pp:.3f} V  |  "
            f"Vmax: {meas.v_max:.3f} V  |  Vmin: {meas.v_min:.3f} V  |  "
            f"Vavg: {meas.v_avg:.3f} V  |  Trig: {trig_str}  |  "
            f"FPS: {self._current_fps:4.1f}  |  Drop: {dropped}"
        )

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self._disconnect_serial()
        super().closeEvent(event)


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    win = ScopeWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
