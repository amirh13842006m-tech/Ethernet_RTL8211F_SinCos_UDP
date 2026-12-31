"""
FPGA Real-Time UDP Oscilloscope (Sine / Cosine Q1.15)
=====================================================
Desktop GUI application built with PyQt5 (with PySide6 fallback) and PyQtGraph for:
- Sending 5-byte Little-Endian framed control commands (PC -> FPGA)
- Receiving, strictly validating, and decoding (8 + 6*K)-byte Little-Endian
  Q1.15 Sine & Cosine packets (FPGA -> PC) in a dedicated QThread
- Plotting both waveforms in real time with a thread-safe ring buffer
"""

from __future__ import annotations

import collections
import ipaddress
import os
import socket
import struct
import sys
import threading
import time
from typing import Deque, List, Optional, Tuple

import numpy as np

# Load PyQt5 BEFORE importing pyqtgraph so pyqtgraph does not auto-load
# a conflicting PySide6 DLL inside Anaconda's base environment.
try:
    os.environ["PYQTGRAPH_QT_LIB"] = "PyQt5"
    from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal as Signal
    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import (
        QApplication,
        QFormLayout,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QLabel,
        QLineEdit,
        QMainWindow,
        QMessageBox,
        QPlainTextEdit,
        QPushButton,
        QSizePolicy,
        QSpinBox,
        QVBoxLayout,
        QWidget,
    )

    ALIGN_CENTER = Qt.AlignCenter
    DASH_LINE = Qt.DashLine
    SIZE_EXPANDING = QSizePolicy.Expanding
    FONT_BOLD = QFont.Bold
except ImportError:
    os.environ["PYQTGRAPH_QT_LIB"] = "PySide6"
    from PySide6.QtCore import Qt, QThread, QTimer, Signal
    from PySide6.QtGui import QFont
    from PySide6.QtWidgets import (
        QApplication,
        QFormLayout,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QLabel,
        QLineEdit,
        QMainWindow,
        QMessageBox,
        QPlainTextEdit,
        QPushButton,
        QSizePolicy,
        QSpinBox,
        QVBoxLayout,
        QWidget,
    )

    ALIGN_CENTER = Qt.AlignmentFlag.AlignCenter
    DASH_LINE = Qt.PenStyle.DashLine
    SIZE_EXPANDING = QSizePolicy.Policy.Expanding
    FONT_BOLD = QFont.Weight.Bold

import pyqtgraph as pg

# =============================================================================
# Protocol Constants (Little-Endian)
# =============================================================================
HEADER_BYTE: int = 0xAA
FOOTER_BYTE: int = 0xBB

CMD_START: int = 0xAB
CMD_STOP: int = 0xCD

SINE_SEP: int = 0xCC
COSINE_SEP: int = 0xDD

# 0xABCD on the wire in Little-Endian is b"\xCD\xAB".
# Change to b"\xAB\xCD" if your FPGA transmits big-endian marker bytes.
MID_MARKER: bytes = b"\xCD\xAB"

# 0xCDEF on the wire in Little-Endian is b"\xEF\xCD".
# Change to b"\xCD\xEF" if your FPGA transmits big-endian marker bytes.
END_MARKER: bytes = b"\xEF\xCD"

Q15_SCALE: float = 32768.0
FREQ_STEP_MIN: int = -32767
FREQ_STEP_MAX: int = 32767

# Packed 3-byte record per sample: [1-byte separator | 2-byte little-endian int16]
SAMPLE_RECORD_DTYPE = np.dtype([("sep", "u1"), ("val", "<i2")])


# =============================================================================
# Protocol Packing & Strict Offset-Based Parsing
# =============================================================================
def pack_command_packet(is_start: bool, freq_step: int) -> bytes:
    """Pack a 5-byte Little-Endian control command packet (PC -> FPGA)."""
    if not (FREQ_STEP_MIN <= freq_step <= FREQ_STEP_MAX):
        raise ValueError(
            f"Frequency step {freq_step} out of range [{FREQ_STEP_MIN}, {FREQ_STEP_MAX}]"
        )
    cmd_byte = CMD_START if is_start else CMD_STOP
    return struct.pack("<BBhB", HEADER_BYTE, cmd_byte, freq_step, FOOTER_BYTE)


def parse_fpga_packet(
    data: bytes,
) -> Tuple[Optional[Tuple[int, np.ndarray, np.ndarray]], Optional[str]]:
    """
    Strictly validate and decode an incoming FPGA UDP packet using exact
    offsets derived from K (no blind byte scanning).

    Expected layout (Little-Endian, total length = 8 + 6 * K):
      [0]                 : 0xAA (HEADER_BYTE)
      [1..2]              : K (uint16, <H, K > 0)
      [3 .. 3+3K-1]       : K x (0xCC + int16 Q1.15 sine sample)
      [3+3K .. 4+3K]      : MID_MARKER (2 bytes, default 0xABCD -> b'\\xCD\\xAB')
      [5+3K .. 5+6K-1]    : K x (0xDD + int16 Q1.15 cosine sample)
      [5+6K .. 6+6K]      : END_MARKER (2 bytes, default 0xCDEF -> b'\\xEF\\xCD')
      [7+6K]              : 0xBB (FOOTER_BYTE)
    """
    pkt_len = len(data)
    if pkt_len < 3:
        return None, f"Packet too short ({pkt_len} bytes; minimum header+K is 3 bytes)"

    if data[0] != HEADER_BYTE:
        return (
            None,
            f"Invalid header byte 0x{data[0]:02X} (expected 0x{HEADER_BYTE:02X})",
        )

    (k,) = struct.unpack_from("<H", data, 1)
    if k == 0:
        return None, "Invalid sample count K=0 (must be > 0)"

    expected_len = 8 + 6 * k
    if pkt_len != expected_len:
        return (
            None,
            f"Length mismatch: got {pkt_len} bytes, expected {expected_len} for K={k}",
        )

    footer_offset = 7 + 6 * k
    if data[footer_offset] != FOOTER_BYTE:
        return (
            None,
            f"Invalid footer byte 0x{data[footer_offset]:02X} at offset {footer_offset} "
            f"(expected 0x{FOOTER_BYTE:02X})",
        )

    mid_offset = 3 + 3 * k
    mid_bytes = data[mid_offset : mid_offset + 2]
    if mid_bytes != MID_MARKER:
        return (
            None,
            f"Invalid MID_MARKER {mid_bytes.hex().upper()} at offset {mid_offset} "
            f"(expected {MID_MARKER.hex().upper()})",
        )

    end_offset = 5 + 6 * k
    end_bytes = data[end_offset : end_offset + 2]
    if end_bytes != END_MARKER:
        return (
            None,
            f"Invalid END_MARKER {end_bytes.hex().upper()} at offset {end_offset} "
            f"(expected {END_MARKER.hex().upper()})",
        )

    # Decode Sine block at exact offset 3 (length 3*K)
    sine_records = np.frombuffer(data, dtype=SAMPLE_RECORD_DTYPE, count=k, offset=3)
    if not np.all(sine_records["sep"] == SINE_SEP):
        bad_idx = int(np.flatnonzero(sine_records["sep"] != SINE_SEP)[0])
        bad_val = int(sine_records["sep"][bad_idx])
        return (
            None,
            f"Invalid Sine separator 0x{bad_val:02X} at sample #{bad_idx} "
            f"(offset {3 + 3 * bad_idx}, expected 0x{SINE_SEP:02X})",
        )

    # Decode Cosine block at exact offset 5 + 3*K (length 3*K)
    cos_offset = 5 + 3 * k
    cos_records = np.frombuffer(
        data, dtype=SAMPLE_RECORD_DTYPE, count=k, offset=cos_offset
    )
    if not np.all(cos_records["sep"] == COSINE_SEP):
        bad_idx = int(np.flatnonzero(cos_records["sep"] != COSINE_SEP)[0])
        bad_val = int(cos_records["sep"][bad_idx])
        return (
            None,
            f"Invalid Cosine separator 0x{bad_val:02X} at sample #{bad_idx} "
            f"(offset {cos_offset + 3 * bad_idx}, expected 0x{COSINE_SEP:02X})",
        )

    sine = sine_records["val"].astype(np.float64) / Q15_SCALE
    cosine = cos_records["val"].astype(np.float64) / Q15_SCALE
    return (k, sine, cosine), None


# =============================================================================
# Thread-Safe Ring Buffer & Telemetry Store
# =============================================================================
class RingBuffer:
    """Fixed-capacity NumPy circular buffer (not internally locked)."""

    def __init__(self, capacity: int) -> None:
        self._capacity = max(1, int(capacity))
        self._buf = np.zeros(self._capacity, dtype=np.float64)
        self._write_pos = 0
        self._count = 0

    @property
    def capacity(self) -> int:
        return self._capacity

    def append(self, values: np.ndarray) -> None:
        n = len(values)
        if n == 0:
            return
        cap = self._capacity
        if n >= cap:
            self._buf[:] = values[-cap:]
            self._write_pos = 0
            self._count = cap
            return

        first_chunk = min(n, cap - self._write_pos)
        self._buf[self._write_pos : self._write_pos + first_chunk] = values[:first_chunk]
        remaining = n - first_chunk
        if remaining > 0:
            self._buf[:remaining] = values[first_chunk:]
        self._write_pos = (self._write_pos + n) % cap
        self._count = min(cap, self._count + n)

    def get_ordered(self) -> np.ndarray:
        if self._count == 0:
            return np.empty(0, dtype=np.float64)
        if self._count < self._capacity:
            return self._buf[: self._count].copy()
        if self._write_pos == 0:
            return self._buf.copy()
        return np.concatenate((self._buf[self._write_pos :], self._buf[: self._write_pos]))

    def resize(self, new_capacity: int) -> None:
        new_cap = max(1, int(new_capacity))
        if new_cap == self._capacity:
            return
        existing = self.get_ordered()
        self._capacity = new_cap
        self._buf = np.zeros(new_cap, dtype=np.float64)
        self._write_pos = 0
        self._count = 0
        if len(existing) > 0:
            self.append(existing)

    def clear(self) -> None:
        self._write_pos = 0
        self._count = 0


class StreamDataStore:
    """Thread-safe bridge between the UDP receiver QThread and the GUI QTimer."""

    def __init__(self, window_size: int = 1000) -> None:
        self._lock = threading.Lock()
        self._sine_buf = RingBuffer(window_size)
        self._cos_buf = RingBuffer(window_size)
        self._valid_packets = 0
        self._invalid_packets = 0
        self._last_k = 0
        self._last_error = "None"
        self._dirty = False
        self._pending_errors: Deque[str] = collections.deque(maxlen=30)

    def push_valid(self, k: int, sine: np.ndarray, cosine: np.ndarray) -> None:
        with self._lock:
            self._sine_buf.append(sine)
            self._cos_buf.append(cosine)
            self._valid_packets += 1
            self._last_k = k
            self._dirty = True

    def push_invalid(self, reason: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        with self._lock:
            self._invalid_packets += 1
            self._last_error = reason
            self._pending_errors.append(f"[{timestamp}] RX INVALID: {reason}")

    def set_window_size(self, new_size: int) -> None:
        with self._lock:
            self._sine_buf.resize(new_size)
            self._cos_buf.resize(new_size)
            self._dirty = True

    def clear_waveforms(self) -> None:
        with self._lock:
            self._sine_buf.clear()
            self._cos_buf.clear()
            self._dirty = True

    def reset_stats(self) -> None:
        with self._lock:
            self._valid_packets = 0
            self._invalid_packets = 0
            self._last_k = 0
            self._last_error = "None"
            self._pending_errors.clear()

    def read_snapshot(
        self, include_waveforms: bool
    ) -> Tuple[
        Optional[np.ndarray],
        Optional[np.ndarray],
        int,
        int,
        int,
        str,
        List[str],
    ]:
        with self._lock:
            sine_arr: Optional[np.ndarray] = None
            cos_arr: Optional[np.ndarray] = None
            if include_waveforms and self._dirty:
                sine_arr = self._sine_buf.get_ordered()
                cos_arr = self._cos_buf.get_ordered()
                self._dirty = False

            errors = list(self._pending_errors)
            self._pending_errors.clear()

            return (
                sine_arr,
                cos_arr,
                self._valid_packets,
                self._invalid_packets,
                self._last_k,
                self._last_error,
                errors,
            )


# =============================================================================
# Background UDP Receiver Thread
# =============================================================================
class UdpReceiverThread(QThread):
    """Dedicated QThread that receives and parses UDP packets without blocking the GUI."""

    fatal_error = Signal(str)

    def __init__(self, sock: socket.socket, store: StreamDataStore) -> None:
        super().__init__()
        self._sock = sock
        self._store = store
        self._running = True

    def stop(self) -> None:
        self._running = False

    def run(self) -> None:
        self._sock.settimeout(0.1)
        while self._running:
            try:
                data, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except ConnectionResetError:
                # Windows UDP sockets can raise WSAECONNRESET (10054) after an ICMP
                # Port Unreachable on a previous sendto(). Ignore and keep listening.
                continue
            except OSError as exc:
                if self._running:
                    self.fatal_error.emit(f"UDP socket error: {exc}")
                break

            parsed, err = parse_fpga_packet(data)
            if err is not None:
                self._store.push_invalid(err)
            elif parsed is not None:
                k, sine, cosine = parsed
                self._store.push_valid(k, sine, cosine)


# =============================================================================
# Main Desktop GUI Window
# =============================================================================
class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("FPGA UDP Sine/Cosine Real-Time Monitor (Q1.15)")
        self.resize(1220, 780)

        self._store = StreamDataStore(window_size=1000)
        self._sock: Optional[socket.socket] = None
        self._rx_thread: Optional[UdpReceiverThread] = None
        self._plot_paused = False

        # Packet rate calculation state
        self._last_rate_time = time.monotonic()
        self._last_total_packets = 0
        self._current_pkt_rate = 0.0

        self._build_ui()
        self._apply_styles()

        # 30 ms GUI refresh timer (~33 FPS)
        self._refresh_timer = QTimer(self)
        self._refresh_timer.setInterval(30)
        self._refresh_timer.timeout.connect(self._on_refresh_timer)
        self._refresh_timer.start()

    def _build_ui(self) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setSpacing(10)
        root_layout.setContentsMargins(10, 10, 10, 10)

        top_row = QHBoxLayout()
        top_row.setSpacing(10)
        top_row.addWidget(self._create_network_group(), stretch=1)
        top_row.addWidget(self._create_command_group(), stretch=1)
        root_layout.addLayout(top_row)

        root_layout.addWidget(self._create_plot_group(), stretch=5)

        bottom_row = QHBoxLayout()
        bottom_row.setSpacing(10)
        bottom_row.addWidget(self._create_telemetry_group(), stretch=2)
        bottom_row.addWidget(self._create_log_group(), stretch=3)
        root_layout.addLayout(bottom_row, stretch=1)

    def _create_network_group(self) -> QGroupBox:
        group = QGroupBox("1. UDP Network Settings")
        layout = QGridLayout(group)
        layout.setSpacing(8)

        self.target_ip_edit = QLineEdit("192.168.1.50")
        self.target_ip_edit.setPlaceholderText("e.g. 192.168.1.50")

        self.target_port_spin = QSpinBox()
        self.target_port_spin.setRange(1, 65535)
        self.target_port_spin.setValue(5000)

        self.local_port_spin = QSpinBox()
        self.local_port_spin.setRange(1, 65535)
        self.local_port_spin.setValue(5001)

        self.listen_btn = QPushButton("Start Listening")
        self.listen_btn.setCheckable(True)
        self.listen_btn.setMinimumHeight(34)
        self.listen_btn.clicked.connect(self._on_toggle_listening)

        self.listen_status_label = QLabel("Socket: Closed")
        self.listen_status_label.setAlignment(ALIGN_CENTER)

        layout.addWidget(QLabel("Target / FPGA IP:"), 0, 0)
        layout.addWidget(self.target_ip_edit, 0, 1)
        layout.addWidget(QLabel("Target / FPGA Port:"), 0, 2)
        layout.addWidget(self.target_port_spin, 0, 3)

        layout.addWidget(QLabel("Local Bind Port:"), 1, 0)
        layout.addWidget(self.local_port_spin, 1, 1)
        layout.addWidget(self.listen_btn, 1, 2)
        layout.addWidget(self.listen_status_label, 1, 3)

        return group

    def _create_command_group(self) -> QGroupBox:
        group = QGroupBox("2. FPGA Command Control (PC -> FPGA, 5 Bytes LE)")
        layout = QGridLayout(group)
        layout.setSpacing(8)

        self.freq_step_spin = QSpinBox()
        self.freq_step_spin.setRange(FREQ_STEP_MIN, FREQ_STEP_MAX)
        self.freq_step_spin.setValue(100)
        self.freq_step_spin.setSingleStep(10)
        self.freq_step_spin.setToolTip("Signed 16-bit Frequency Step (-32767 to +32767)")

        # Toggle button strictly selects state; NO packet is sent on toggle!
        self.mode_toggle_btn = QPushButton()
        self.mode_toggle_btn.setCheckable(True)
        self.mode_toggle_btn.setChecked(True)  # Default selected mode: Start (0xAB)
        self.mode_toggle_btn.setMinimumHeight(34)
        self.mode_toggle_btn.toggled.connect(self._update_mode_button_visual)

        # Packet is sent ONLY when this button is clicked
        self.send_cmd_btn = QPushButton("Send")
        self.send_cmd_btn.setMinimumHeight(34)
        self.send_cmd_btn.clicked.connect(self._on_send_command)

        self.tx_preview_label = QLabel()
        self.tx_preview_label.setFont(QFont("Consolas", 9))

        self.freq_step_spin.valueChanged.connect(self._update_tx_preview)
        self.mode_toggle_btn.toggled.connect(self._update_tx_preview)

        layout.addWidget(QLabel("Frequency Step (int16):"), 0, 0)
        layout.addWidget(self.freq_step_spin, 0, 1)
        layout.addWidget(self.mode_toggle_btn, 0, 2)
        layout.addWidget(self.send_cmd_btn, 0, 3)

        layout.addWidget(QLabel("Frame Preview (Hex):"), 1, 0)
        layout.addWidget(self.tx_preview_label, 1, 1, 1, 3)

        self._update_mode_button_visual(self.mode_toggle_btn.isChecked())
        self._update_tx_preview()
        return group

    def _create_plot_group(self) -> QGroupBox:
        group = QGroupBox("3. Real-Time Sine & Cosine Waveforms (Q1.15)")
        vbox = QVBoxLayout(group)
        vbox.setSpacing(6)

        controls = QHBoxLayout()
        controls.setSpacing(10)

        controls.addWidget(QLabel("Window Size (Samples):"))
        self.window_size_spin = QSpinBox()
        self.window_size_spin.setRange(50, 100000)
        self.window_size_spin.setSingleStep(100)
        self.window_size_spin.setValue(1000)
        self.window_size_spin.valueChanged.connect(self._on_window_size_changed)
        controls.addWidget(self.window_size_spin)

        controls.addStretch(1)

        self.pause_plot_btn = QPushButton("Pause Plot")
        self.pause_plot_btn.setCheckable(True)
        self.pause_plot_btn.clicked.connect(self._on_toggle_pause_plot)
        controls.addWidget(self.pause_plot_btn)

        self.clear_plot_btn = QPushButton("Clear Plot")
        self.clear_plot_btn.clicked.connect(self._on_clear_plot)
        controls.addWidget(self.clear_plot_btn)

        vbox.addLayout(controls)

        pg.setConfigOptions(antialias=True)
        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setBackground("#11161F")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.setLabel("left", "Amplitude (Q1.15)")
        self.plot_widget.setLabel("bottom", "Sample Index (Rolling Window)")
        self.plot_widget.setYRange(-1.1, 1.1, padding=0.0)
        self.plot_widget.enableAutoRange(axis="y", enable=False)
        self.plot_widget.setXRange(0, self.window_size_spin.value() - 1, padding=0.01)
        self.plot_widget.setLimits(yMin=-2.0, yMax=2.0)

        legend = self.plot_widget.addLegend(offset=(12, 10))
        legend.setBrush(pg.mkBrush(20, 26, 38, 180))

        zero_line = pg.InfiniteLine(
            pos=0.0,
            angle=0,
            pen=pg.mkPen(color="#4A5568", width=1, style=DASH_LINE),
        )
        self.plot_widget.addItem(zero_line)

        self.sine_curve = self.plot_widget.plot(
            pen=pg.mkPen(color="#00D4FF", width=2), name="Sine (0xCC)"
        )
        self.cosine_curve = self.plot_widget.plot(
            pen=pg.mkPen(color="#FF9F1C", width=2), name="Cosine (0xDD)"
        )

        self.plot_widget.setSizePolicy(SIZE_EXPANDING, SIZE_EXPANDING)
        vbox.addWidget(self.plot_widget)

        return group

    def _create_telemetry_group(self) -> QGroupBox:
        group = QGroupBox("4. Telemetry & Packet Statistics")
        layout = QFormLayout(group)
        layout.setSpacing(6)

        mono_font = QFont("Consolas", 10, FONT_BOLD)

        self.valid_pkts_label = QLabel("0")
        self.valid_pkts_label.setFont(mono_font)
        self.valid_pkts_label.setStyleSheet("color: #2ECC71;")

        self.invalid_pkts_label = QLabel("0")
        self.invalid_pkts_label.setFont(mono_font)
        self.invalid_pkts_label.setStyleSheet("color: #E74C3C;")

        self.pkt_rate_label = QLabel("0.0 pkt/s")
        self.pkt_rate_label.setFont(mono_font)
        self.pkt_rate_label.setStyleSheet("color: #00D4FF;")

        self.last_k_label = QLabel("-")
        self.last_k_label.setFont(mono_font)

        self.reset_stats_btn = QPushButton("Reset Counters")
        self.reset_stats_btn.clicked.connect(self._on_reset_stats)

        layout.addRow("Valid Packets:", self.valid_pkts_label)
        layout.addRow("Invalid Packets:", self.invalid_pkts_label)
        layout.addRow("Receive Rate:", self.pkt_rate_label)
        layout.addRow("Last K Received:", self.last_k_label)
        layout.addRow(self.reset_stats_btn)

        return group

    def _create_log_group(self) -> QGroupBox:
        group = QGroupBox("Status & Last Error Log")
        vbox = QVBoxLayout(group)
        vbox.setSpacing(6)

        self.last_error_label = QLabel("Last Error: None")
        self.last_error_label.setStyleSheet("color: #F39C12; font-weight: bold;")
        self.last_error_label.setWordWrap(True)

        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(200)
        self.log_box.setFont(QFont("Consolas", 9))

        vbox.addWidget(self.last_error_label)
        vbox.addWidget(self.log_box)
        return group

    def _apply_styles(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget {
                background-color: #181E29;
                color: #E6EDF3;
                font-size: 10pt;
            }
            QGroupBox {
                border: 1px solid #303B4F;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 8px;
                font-weight: bold;
                color: #9FB3C8;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
            QLineEdit, QSpinBox, QPlainTextEdit {
                background-color: #11161F;
                border: 1px solid #364156;
                border-radius: 4px;
                padding: 4px 6px;
                color: #F0F6FC;
            }
            QPushButton {
                background-color: #263244;
                border: 1px solid #3D4D66;
                border-radius: 5px;
                padding: 5px 12px;
                font-weight: bold;
                color: #F0F6FC;
            }
            QPushButton:hover {
                background-color: #324259;
            }
            QPushButton:pressed {
                background-color: #1E2736;
            }
            """
        )
        self.send_cmd_btn.setStyleSheet(
            """
            QPushButton {
                background-color: #2563EB;
                border: 1px solid #3B82F6;
                color: white;
                font-weight: bold;
            }
            QPushButton:hover { background-color: #1D4ED8; }
            QPushButton:pressed { background-color: #1E40AF; }
            """
        )

    def _update_mode_button_visual(self, is_start: bool) -> None:
        if is_start:
            self.mode_toggle_btn.setText("START (0xAB)")
            self.mode_toggle_btn.setStyleSheet(
                """
                QPushButton {
                    background-color: #15803D;
                    border: 1px solid #22C55E;
                    color: #FFFFFF;
                    font-weight: bold;
                }
                QPushButton:hover { background-color: #166534; }
                """
            )
        else:
            self.mode_toggle_btn.setText("STOP (0xCD)")
            self.mode_toggle_btn.setStyleSheet(
                """
                QPushButton {
                    background-color: #B91C1C;
                    border: 1px solid #EF4444;
                    color: #FFFFFF;
                    font-weight: bold;
                }
                QPushButton:hover { background-color: #991B1B; }
                """
            )

    def _update_tx_preview(self) -> None:
        pkt = pack_command_packet(
            is_start=self.mode_toggle_btn.isChecked(),
            freq_step=self.freq_step_spin.value(),
        )
        hex_str = " ".join(f"{b:02X}" for b in pkt)
        self.tx_preview_label.setText(f"[{hex_str}]  (5 bytes, Little-Endian)")

    def _on_send_command(self) -> None:
        target_ip = self.target_ip_edit.text().strip()
        target_port = self.target_port_spin.value()

        try:
            ipaddress.ip_address(target_ip)
        except ValueError:
            QMessageBox.warning(self, "Invalid Target IP", f"Invalid IP address: '{target_ip}'")
            return

        is_start = self.mode_toggle_btn.isChecked()
        step = self.freq_step_spin.value()
        payload = pack_command_packet(is_start=is_start, freq_step=step)
        hex_str = " ".join(f"{b:02X}" for b in payload)

        try:
            if self._sock is not None:
                self._sock.sendto(payload, (target_ip, target_port))
            else:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx_sock:
                    tx_sock.sendto(payload, (target_ip, target_port))
        except OSError as exc:
            self._append_log(f"TX ERROR to {target_ip}:{target_port}: {exc}")
            QMessageBox.critical(self, "UDP Send Failed", str(exc))
            return

        mode_name = "START" if is_start else "STOP"
        self._append_log(
            f"TX -> {target_ip}:{target_port} | {mode_name}, step={step} | [{hex_str}]"
        )

    def _on_toggle_listening(self, checked: bool) -> None:
        if checked:
            self._start_listening()
        else:
            self._stop_listening()

    def _start_listening(self) -> None:
        local_port = self.local_port_spin.value()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            except OSError:
                pass
            if hasattr(socket, "SIO_UDP_CONNRESET"):
                try:
                    sock.ioctl(socket.SIO_UDP_CONNRESET, False)
                except OSError:
                    pass
            sock.bind(("0.0.0.0", local_port))
        except OSError as exc:
            sock.close()
            self.listen_btn.blockSignals(True)
            self.listen_btn.setChecked(False)
            self.listen_btn.blockSignals(False)
            self._append_log(f"BIND ERROR on port {local_port}: {exc}")
            QMessageBox.critical(
                self,
                "UDP Bind Failed",
                f"Could not bind local UDP port {local_port}:\n{exc}",
            )
            return

        self._sock = sock
        self._rx_thread = UdpReceiverThread(sock, self._store)
        self._rx_thread.fatal_error.connect(self._on_rx_fatal_error)
        self._rx_thread.start()

        self.local_port_spin.setEnabled(False)
        self.listen_btn.setText("Stop Listening")
        self.listen_btn.setStyleSheet(
            "QPushButton { background-color: #B45309; border: 1px solid #F59E0B; color: white; }"
        )
        self.listen_status_label.setText(f"Listening: 0.0.0.0:{local_port}")
        self.listen_status_label.setStyleSheet("color: #2ECC71; font-weight: bold;")
        self._append_log(f"UDP listener started on 0.0.0.0:{local_port}")

    def _stop_listening(self) -> None:
        if self._rx_thread is not None:
            self._rx_thread.stop()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._rx_thread is not None:
            self._rx_thread.wait(1500)
            self._rx_thread = None

        self.local_port_spin.setEnabled(True)
        self.listen_btn.blockSignals(True)
        self.listen_btn.setChecked(False)
        self.listen_btn.blockSignals(False)
        self.listen_btn.setText("Start Listening")
        self.listen_btn.setStyleSheet("")
        self.listen_status_label.setText("Socket: Closed")
        self.listen_status_label.setStyleSheet("color: #9FB3C8;")
        self._append_log("UDP listener stopped.")

    def _on_rx_fatal_error(self, message: str) -> None:
        self._append_log(message)
        self._stop_listening()

    def _on_window_size_changed(self, value: int) -> None:
        self._store.set_window_size(value)
        self.plot_widget.setXRange(0, max(value - 1, 1), padding=0.01)

    def _on_toggle_pause_plot(self, paused: bool) -> None:
        self._plot_paused = paused
        if paused:
            self.pause_plot_btn.setText("Resume Plot")
            self.pause_plot_btn.setStyleSheet(
                "QPushButton { background-color: #B45309; border: 1px solid #F59E0B; color: white; }"
            )
        else:
            self.pause_plot_btn.setText("Pause Plot")
            self.pause_plot_btn.setStyleSheet("")

    def _on_clear_plot(self) -> None:
        self._store.clear_waveforms()
        self.sine_curve.setData([], [])
        self.cosine_curve.setData([], [])

    def _on_reset_stats(self) -> None:
        self._store.reset_stats()
        self._last_total_packets = 0
        self._last_rate_time = time.monotonic()
        self._current_pkt_rate = 0.0
        self.valid_pkts_label.setText("0")
        self.invalid_pkts_label.setText("0")
        self.pkt_rate_label.setText("0.0 pkt/s")
        self.last_k_label.setText("-")
        self.last_error_label.setText("Last Error: None")

    def _on_refresh_timer(self) -> None:
        (
            sine_arr,
            cos_arr,
            valid_pkts,
            invalid_pkts,
            last_k,
            last_error,
            new_errors,
        ) = self._store.read_snapshot(include_waveforms=not self._plot_paused)

        if sine_arr is not None and cos_arr is not None:
            self.sine_curve.setData(sine_arr)
            self.cosine_curve.setData(cos_arr)

        self.valid_pkts_label.setText(f"{valid_pkts:,}")
        self.invalid_pkts_label.setText(f"{invalid_pkts:,}")
        self.last_k_label.setText(str(last_k) if last_k > 0 else "-")
        self.last_error_label.setText(f"Last Error: {last_error}")

        now = time.monotonic()
        elapsed = now - self._last_rate_time
        if elapsed >= 0.5:
            total_pkts = valid_pkts + invalid_pkts
            delta_pkts = max(0, total_pkts - self._last_total_packets)
            self._current_pkt_rate = delta_pkts / elapsed
            self._last_total_packets = total_pkts
            self._last_rate_time = now
            self.pkt_rate_label.setText(f"{self._current_pkt_rate:,.1f} pkt/s")

        for err_msg in new_errors:
            self.log_box.appendPlainText(err_msg)

    def _append_log(self, text: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_box.appendPlainText(f"[{timestamp}] {text}")

    def closeEvent(self, event) -> None:
        self._refresh_timer.stop()
        self._stop_listening()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    exec_fn = getattr(app, "exec", None) or app.exec_
    sys.exit(exec_fn())


if __name__ == "__main__":
    main()