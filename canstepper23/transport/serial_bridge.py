# Adapted from can_stepper/canstepper/transport/serial_bridge.py (grafito-canstepper 0.2.1, commit 30dcde9).
"""USB CDC serial bridge transport.

A NEMA 23 node with the USB CDC bridge firmware bridges its USB-C port
(USB_DP/USB_DN on the STM32) to the CAN bus: lines written to the port
become CAN frames (and are executed by the bridging node when addressed to
it), and every frame the node sees on the bus — plus its own telemetry — is
printed as a line.
"""

from __future__ import annotations

import collections
import threading
import time

from typing import List, Optional

from ..exceptions import TransportError
from ..protocol import Frame, decode_line, encode_line
from .base import Transport


class SerialBridgeTransport(Transport):
    """Speak GCSP over a node's USB serial port.

    Requires ``pyserial`` (``pip install pyserial``); imported lazily so the
    rest of the package (and the simulator) works without it.

    The board's ``#`` debug lines are not frames; the last ``DEBUG_LINES`` of
    them are kept in :attr:`debug_lines` (oldest first) for diagnostics.
    """

    DEBUG_LINES = 200

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 0.05):
        super().__init__()
        self._port = port
        self._baudrate = baudrate
        self._timeout = timeout
        self._tx_lock = threading.Lock()
        self._running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._ser = None
        self._debug: "collections.deque[str]" = collections.deque(maxlen=self.DEBUG_LINES)
        self._debug_count = 0
        self._open()

    @property
    def debug_lines(self) -> List[str]:
        """The board's most recent ``#`` debug lines, oldest first."""
        return list(self._debug)

    @property
    def debug_count(self) -> int:
        """How many ``#`` debug lines have arrived since the port was opened."""
        return self._debug_count

    def send_text(self, line: str) -> None:
        """Send one raw text line (a firmware ``#`` bench command such as ``#encinfo``).

        Replies arrive as ``#`` debug lines: watch :attr:`debug_count` and
        :attr:`debug_lines`.
        """
        data = line.rstrip("\r\n").encode("ascii") + b"\n"
        with self._tx_lock:
            try:
                self._ser.write(data)
            except Exception as exc:
                raise TransportError(f"serial write failed: {exc}") from exc

    def _open(self) -> None:
        try:
            import serial  # pyserial, imported lazily
        except ImportError as exc:  # pragma: no cover - environment dependent
            raise TransportError(
                "pyserial is required for the serial bridge transport: "
                "pip install pyserial"
            ) from exc

        try:
            self._ser = serial.Serial(self._port, self._baudrate, timeout=self._timeout)
        except Exception as exc:
            raise TransportError(f"cannot open serial port {self._port!r}: {exc}") from exc

        # Kept for USB-serial adapters that wire RTS/DTR to reset (the ESP32
        # boards reset while RTS is high and DTR is low, so drop RTS first);
        # STM32 USB CDC ignores the control lines.
        try:
            self._ser.rts = False
            self._ser.dtr = False
        except Exception:
            pass
        try:
            self._ser.reset_input_buffer()
        except Exception:
            pass

        self._running = True
        self._rx_thread = threading.Thread(
            target=self._rx_loop, name=f"canstepper23-rx-{self._port}", daemon=True
        )
        self._rx_thread.start()

    def reopen(self, delay: float = 2.5) -> None:
        """Close and reopen after a USB-node reboot."""
        self.close()
        time.sleep(max(0.0, delay))
        self._open()

    def send(self, frame: Frame) -> None:
        line = encode_line(frame)
        with self._tx_lock:
            try:
                self._ser.write(line)
            except Exception as exc:
                raise TransportError(f"serial write failed: {exc}") from exc

    def flush(self) -> None:
        with self._tx_lock:
            try:
                self._ser.flush()
            except Exception:
                pass

    def _rx_loop(self) -> None:
        # Chunked reads + manual line split. readline() reads byte-at-a-time and
        # some USB serial gadgets raise spurious select() wakeups (readable
        # but 0 bytes), so readline() busy-spins between select and read —
        # ~40-50% of a Pi core even while idle. Chunk reads amortize the syscall
        # and an explicit backoff on empty reads kills the spin.
        # Read what is already buffered (or block for one byte). A fixed
        # read(1024) waits out the whole timeout unless 1 KiB arrives, which
        # added a flat 50 ms to every request/reply round trip.
        buf = b""
        while self._running:
            try:
                raw = self._ser.read(self._ser.in_waiting or 1)
            except Exception:
                if self._running:
                    continue
                return
            if not raw:
                # Spurious wakeup or true silence: yield instead of spinning.
                time.sleep(0.002)
                continue
            buf += raw
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if line.startswith(b"#"):
                    self._debug.append(line.decode("utf-8", "replace").strip())
                    self._debug_count += 1
                    continue
                frame = decode_line(line)
                if frame is not None:
                    try:
                        self._deliver(frame)
                    except Exception:
                        # A misbehaving consumer must not kill the RX loop.
                        pass

    def close(self) -> None:
        if not self._running:
            return
        self._running = False
        try:
            self._ser.close()
        except Exception:
            pass
        self._rx_thread.join(timeout=1.0)
