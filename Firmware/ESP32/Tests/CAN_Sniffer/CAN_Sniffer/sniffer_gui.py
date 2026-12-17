"""Standalone passive CAN sniffer desktop application. No CAN writes."""
import sys
import threading
import time

from PySide6.QtCore import QTimer
from PySide6.QtGui import QFontDatabase, QTextCursor
from PySide6.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                              QMainWindow, QMessageBox, QPlainTextEdit,
                              QPushButton, QVBoxLayout, QWidget)
import serial
from serial.tools import list_ports

from capture import BAUD_CHOICES
from stream_decoder import SessionLog

DISPLAY_LINES = 10000
# Explicit stop rather than silently discard evidence or exhaust PC memory.
SESSION_LIMIT = 500000


class CaptureSession:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.lines = []
        self.frames = 0
        self.errors = 0
        self.thread = threading.Thread(target=self.run, name="can-sniffer")
        self.thread.start()

    def append(self, lines, frames=None, errors=None):
        with self.lock:
            self.lines.extend(lines)
            if frames is not None:
                self.frames, self.errors = frames, errors
            return len(self.lines)

    def run(self):
        log = SessionLog(self.baud)
        connection = None
        self.append([f"START port={self.port} uart={self.baud} CAN=1000000 "
                     "passive; timestamps are ESP32 microseconds"])
        try:
            connection = serial.Serial(port=None, baudrate=self.baud, timeout=.05)
            connection.dtr = False
            connection.rts = False
            connection.port = self.port
            connection.open()
            while not self.stop.is_set():
                chunk = connection.read(min(max(connection.in_waiting, 1), 65536))
                if chunk:
                    size = self.append(log.feed(chunk), log.frames, log.errors)
                    if size >= SESSION_LIMIT:
                        self.append(["WARNING: session limit reached; capture stopped."])
                        break
            # Read only the bytes already buffered at stop, not an unbounded
            # drain of an active bus. Vendor traffic should be closed first.
            remaining = connection.in_waiting
            while remaining > 0:
                chunk = connection.read(min(remaining, 65536))
                if not chunk:
                    break
                remaining -= len(chunk)
                self.append(log.feed(chunk), log.frames, log.errors)
        except (serial.SerialException, OSError) as exc:
            self.append([f"SERIAL_ERROR {exc}"])
        except Exception as exc:
            self.append([f"CAPTURE_ERROR {type(exc).__name__}: {exc}"])
        finally:
            if connection is not None:
                try:
                    connection.close()
                except (serial.SerialException, OSError) as exc:
                    self.append([f"SERIAL_CLOSE_ERROR {exc}"])
            self.append(log.finish() + ["STOP"], log.frames, log.errors)

    def snapshot(self, start):
        with self.lock:
            end = len(self.lines)
            return (end, self.lines[max(start, end - DISPLAY_LINES):end],
                    self.frames, self.errors)

    def copy_text(self):
        with self.lock:
            return "\n".join(self.lines)


class SnifferWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("GP CAN Sniffer")
        self.resize(1000, 650)
        self.session = None
        self.cursor = 0
        self.started = 0.0
        self.port = QComboBox()
        self.port.setEditable(True)
        self.baud = QComboBox()
        self.baud.addItems(str(x) for x in BAUD_CHOICES)
        self.baud.setCurrentText("1500000")
        self.refresh = QPushButton("Refresh")
        self.refresh.clicked.connect(self.refresh_ports)
        self.start = QPushButton("Start")
        self.start.clicked.connect(self.start_capture)
        self.stop = QPushButton("Stop")
        self.stop.clicked.connect(self.stop_capture)
        self.stop.setEnabled(False)
        self.copy = QPushButton("Copy log")
        self.copy.clicked.connect(self.copy_log)
        self.copy.setEnabled(False)
        self.clear = QPushButton("Clear")
        self.clear.clicked.connect(self.clear_log)
        self.clear.setEnabled(False)
        controls = QHBoxLayout()
        for widget in (QLabel("Port"), self.port, self.refresh, QLabel("UART baud"),
                       self.baud, self.start, self.stop, self.copy, self.clear):
            controls.addWidget(widget)
        controls.addStretch()
        self.status = QLabel("Idle — match UART baud to the flashed sniffer.")
        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.output.setFont(QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))
        self.output.setMaximumBlockCount(DISPLAY_LINES)
        layout = QVBoxLayout()
        layout.addLayout(controls)
        layout.addWidget(self.status)
        layout.addWidget(QLabel("Live log: latest 10,000 lines. Copy log: complete session."))
        layout.addWidget(self.output)
        body = QWidget()
        body.setLayout(layout)
        self.setCentralWidget(body)
        self.refresh_ports()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_log)
        self.timer.start(100)

    def refresh_ports(self):
        previous = self.port.currentText()
        self.port.clear()
        self.port.addItems([p.device for p in list_ports.comports()])
        if previous:
            self.port.setCurrentText(previous)
        elif not self.port.count():
            self.port.setEditText("COM3")

    def discard_allowed(self):
        if self.session is None:
            return True
        return QMessageBox.question(self, "Discard session?",
                                    "Discard the current in-memory log?") == QMessageBox.StandardButton.Yes

    def start_capture(self):
        port = self.port.currentText().strip()
        if not port or not self.discard_allowed():
            return
        self.output.clear()
        self.cursor = 0
        self.started = time.monotonic()
        self.session = CaptureSession(port, int(self.baud.currentText()))
        self.set_running(True)
        self.copy.setEnabled(True)
        self.status.setText("Capturing...")

    def set_running(self, running):
        for widget in (self.port, self.refresh, self.baud, self.start):
            widget.setEnabled(not running)
        self.stop.setEnabled(running)
        self.clear.setEnabled(not running and self.session is not None)

    def stop_capture(self):
        if self.session is not None:
            self.session.stop.set()
            self.stop.setEnabled(False)
            self.status.setText("Stopping...")

    def update_log(self):
        if self.session is None:
            return
        end, lines, frames, errors = self.session.snapshot(self.cursor)
        if lines:
            if end - self.cursor > DISPLAY_LINES:
                self.output.clear()
            bar = self.output.verticalScrollBar()
            follow = bar.value() >= bar.maximum() - 1
            self.output.appendPlainText("\n".join(lines))
            if follow:
                self.output.moveCursor(QTextCursor.MoveOperation.End)
        self.cursor = end
        running = self.session.thread.is_alive()
        if not running:
            # A final append may occur between the snapshot and is_alive.
            # Next timer tick will collect it before a user can replace session.
            end2, final, frames, errors = self.session.snapshot(self.cursor)
            if final:
                self.output.appendPlainText("\n".join(final))
            self.cursor = end2
            self.set_running(False)
        state = ("Stopping" if self.session.stop.is_set() else "Capturing") if running else "Stopped"
        self.status.setText(f"{state} | frames={frames:,} | observed errors={errors:,} | "
                            f"log lines={self.cursor:,}" +
                            (f" | {time.monotonic()-self.started:.1f}s" if running else ""))

    def copy_log(self):
        if self.session is not None:
            QApplication.clipboard().setText(self.session.copy_text())

    def clear_log(self):
        if self.session and self.session.thread.is_alive():
            return
        if not self.discard_allowed():
            return
        self.session = None
        self.cursor = 0
        self.output.clear()
        self.clear.setEnabled(False)
        self.copy.setEnabled(False)
        self.status.setText("Idle")

    def closeEvent(self, event):
        if not self.discard_allowed():
            event.ignore()
            return
        if self.session and self.session.thread.is_alive():
            self.session.stop.set()
            self.session.thread.join(timeout=1)
            if self.session.thread.is_alive():
                self.status.setText("Stopping serial worker; close after it stops.")
                event.ignore()
                return
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = SnifferWindow()
    window.show()
    sys.exit(app.exec())
