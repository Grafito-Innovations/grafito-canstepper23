"""python-can transport: talk GCSP through any USB-CAN adapter python-can supports.

Useful during bring-up (no bridge firmware needed) and for sniffing the bus.
Requires ``pip install grafito-canstepper23[can]`` (python-can >= 4);
imported lazily so the rest of the package works without it.

Example::

    from canstepper23 import CANStepperBus
    from canstepper23.transport import PythonCanTransport

    bus = CANStepperBus(PythonCanTransport(interface="pcan", channel="PCAN_USBBUS1"))
"""

from __future__ import annotations

import threading
from typing import Any, Optional

from ..exceptions import TransportError
from ..protocol import Frame
from .base import Transport


class PythonCanTransport(Transport):
    """Move GCSP frames through a python-can ``Bus`` (classic CAN, 11-bit IDs)."""

    def __init__(
        self,
        channel: Optional[str] = None,
        interface: Optional[str] = None,
        bitrate: int = 1_000_000,
        **bus_kwargs: Any,
    ):
        super().__init__()
        try:
            import can  # python-can, imported lazily
        except ImportError as exc:  # pragma: no cover - environment dependent
            raise TransportError(
                "python-can is required for PythonCanTransport: "
                "pip install grafito-canstepper23[can]"
            ) from exc
        self._can = can
        try:
            self._bus = can.Bus(
                channel=channel, interface=interface, bitrate=bitrate, **bus_kwargs
            )
        except Exception as exc:
            raise TransportError(f"cannot open CAN interface {interface!r}/{channel!r}: {exc}") from exc
        self._tx_lock = threading.Lock()
        self._running = True
        self._rx_thread = threading.Thread(
            target=self._rx_loop, name="canstepper23-rx-can", daemon=True
        )
        self._rx_thread.start()

    def send(self, frame: Frame) -> None:
        msg = self._can.Message(
            arbitration_id=frame.can_id,
            is_extended_id=False,
            is_remote_frame=frame.rtr,
            data=b"" if frame.rtr else frame.data[:8],
            dlc=0 if frame.rtr else len(frame.data[:8]),
        )
        with self._tx_lock:
            try:
                self._bus.send(msg)
            except Exception as exc:
                raise TransportError(f"CAN send failed: {exc}") from exc

    def _rx_loop(self) -> None:
        while self._running:
            try:
                msg = self._bus.recv(timeout=0.1)
            except Exception:
                if self._running:
                    continue
                return
            if msg is None or msg.is_extended_id or msg.is_error_frame:
                continue
            if not 0 <= msg.arbitration_id <= 0x7FF:
                continue
            frame = Frame(msg.arbitration_id, bool(msg.is_remote_frame), bytes(msg.data))
            try:
                self._deliver(frame)
            except Exception:
                # A misbehaving consumer must not kill the RX loop.
                pass

    def close(self) -> None:
        if not self._running:
            return
        self._running = False
        self._rx_thread.join(timeout=1.0)
        try:
            self._bus.shutdown()
        except Exception:
            pass
