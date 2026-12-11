"""Threaded USB-serial bridge for newline-delimited dashboard protocol v1."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import json
import queue
import threading
import time
from typing import Any, Callable

try:  # Keep simulation mode usable without pyserial installed.
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - exercised on a laptop without pyserial
    serial = None
    list_ports = None


PROTOCOL_VERSION = 1


def available_ports() -> list[dict[str, str]]:
    if list_ports is None:
        return []
    return [{"device": port.device, "description": port.description} for port in list_ports.comports()]


@dataclass
class SerialBridge:
    on_message: Callable[[dict[str, Any]], None]
    on_event: Callable[[str, str], None]
    _port: Any = None
    _thread: threading.Thread | None = None
    _stop: threading.Event = field(default_factory=threading.Event)
    _outgoing: queue.Queue = field(default_factory=lambda: queue.Queue(maxsize=64))
    _incoming: bytearray = field(default_factory=bytearray)
    _discarding_line: bool = False
    connected_port: str | None = None
    baud_rate: int = 115200
    last_rx_monotonic: float | None = None
    rx_lines: int = 0
    tx_lines: int = 0
    recent_diagnostics: deque[str] = field(default_factory=lambda: deque(maxlen=40))

    @property
    def connected(self) -> bool:
        return self._port is not None and bool(getattr(self._port, "is_open", False))

    def connect(self, port: str, baud_rate: int) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed; install dashboard/requirements.txt")
        self.disconnect()
        # Manual control sends a heartbeat every 100 ms and firmware expires it
        # after 350 ms. A 100 ms blocking read plus one-write-per-loop left no
        # scheduling margin and allowed the TX queue to grow continuously.
        device = serial.Serial(port=None, baudrate=baud_rate, timeout=0.02, write_timeout=0.5)
        # Set modem lines before open: CH343 DTR/RTS otherwise reset the ESP32 pose.
        device.dtr = device.rts = False
        device.port = port
        device.open()
        self._port = device
        # A reconnect can begin halfway through a telemetry line that was
        # already buffered by the USB-UART bridge. Drop that stale fragment so
        # the NDJSON decoder always starts on a complete new line.
        self._port.reset_input_buffer()
        self.connected_port, self.baud_rate = port, baud_rate
        self.last_rx_monotonic = None
        self._incoming.clear()
        self._discarding_line = False
        self._stop = threading.Event()
        self._outgoing = queue.Queue(maxsize=64)
        self._thread = threading.Thread(target=self._run,
                                        args=(self._port, self._stop, self._outgoing),
                                        name="esp32-serial", daemon=True)
        self._thread.start()
        self.on_event("SERIAL_CONNECTED", f"{port} @ {baud_rate}")
        self.send({"type": "hello", "protocol_version": PROTOCOL_VERSION})
        self.send({"type": "config.get"})

    def disconnect(self) -> None:
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread and thread is not threading.current_thread():
            thread.join(timeout=0.5)
        if self._port:
            try:
                self._port.close()
            except Exception:
                pass
        was_connected = self.connected_port is not None
        self._port, self.connected_port = None, None
        if was_connected:
            self.on_event("SERIAL_DISCONNECTED", "serial link closed")

    def send(self, payload: dict[str, Any]) -> None:
        if not self.connected:
            raise RuntimeError("ESP32 is not connected")
        message = dict(payload)
        message.setdefault("protocol_version", PROTOCOL_VERSION)
        raw = (json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n").encode()
        if message.get("type") in {"estop", "navigation.stop"}:
            # A queued movement must not delay or follow an operator stop.
            while True:
                try:
                    self._outgoing.get_nowait()
                except queue.Empty:
                    break
        try:
            self._outgoing.put_nowait((time.monotonic(), message.get("type"), raw))
        except queue.Full as exc:
            raise RuntimeError("serial command queue is full; command rejected") from exc

    def snapshot(self) -> dict[str, Any]:
        return {
            "connected": self.connected,
            "transport": "serial",
            "endpoint": self.connected_port,
            "port": self.connected_port,
            "baud_rate": self.baud_rate,
            "last_rx_age_ms": None if self.last_rx_monotonic is None else round((time.monotonic() - self.last_rx_monotonic) * 1000),
            "rx_lines": self.rx_lines,
            "tx_lines": self.tx_lines,
        }

    def _receive_bytes(self, chunk: bytes) -> None:
        for byte in chunk:
            if byte in (10, 13):
                raw = bytes(self._incoming)
                self._incoming.clear()
                if self._discarding_line:
                    self._discarding_line = False
                    continue
                if not raw:
                    continue
                self._receive_line(raw)
            elif not self._discarding_line:
                if len(self._incoming) >= 8192:
                    self._incoming.clear()
                    self._discarding_line = True
                    self.on_event("SERIAL_ERROR", "oversized telemetry line discarded")
                else:
                    self._incoming.append(byte)

    def _receive_line(self, raw: bytes) -> None:
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            return
        self.rx_lines += 1
        if not line.startswith("{"):
            self.recent_diagnostics.append(line)
            self.on_event("ESP32_LOG", line)
            return
        try:
            message = json.loads(line)
            if not isinstance(message, dict):
                raise ValueError("JSON packet is not an object")
            json.dumps(message, allow_nan=False)
            self.on_message(message)
            if message.get("type") in {"telemetry", "wheel_telemetry", "position_verification"}:
                self.last_rx_monotonic = time.monotonic()
        except (TypeError, ValueError) as exc:
            self.on_event("SERIAL_ERROR", str(exc))

    def _run(self, port: Any, stop: threading.Event, outgoing: queue.Queue) -> None:
        while not stop.is_set():
            try:
                # Drain a bounded burst before waiting for RX. This keeps the
                # newest WASD heartbeat close to real time while still yielding
                # regularly to telemetry reception and disconnect handling.
                for _ in range(32):
                    try:
                        queued_at, kind, raw = outgoing.get_nowait()
                    except queue.Empty:
                        break
                    if kind in {"motor.manual", "navigation.destination", "navigation.arm", "navigation.start", "navigation.resume", "calibration.arm", "calibration.move", "calibration.heartbeat"} and time.monotonic() - queued_at > 0.35:
                        continue
                    if stop.is_set():
                        return
                    if port.write(raw) != len(raw):
                        raise OSError("incomplete serial write")
                    self.tx_lines += 1
                chunk = port.read(min(4096, max(1, port.in_waiting)))
                if stop.is_set():
                    return
                self._receive_bytes(chunk)
            except (OSError, ValueError, json.JSONDecodeError) as exc:
                self.recent_diagnostics.append(str(exc))
                self.on_event("SERIAL_ERROR", str(exc))
                if isinstance(exc, OSError):
                    if self._port is port:
                        self.disconnect()
                    return
